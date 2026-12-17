// CeaKinematics: records the CEA build-and-showcase clips in the real engine (Editor::Run hosting the
// scenes with no panels), one deterministic 1/60 s step per frame, 1920x1080 at 60 fps piped to ffmpeg.
//
//   rover   empty studio -> the rover built piece by piece (BuildSequence.cpp) -> material pass ->
//           live motion in the same shot: LiDAR spin-up, a skid-steer lane change with an x-ray beat
//           (tub and lid ghosted: gearmotors, electronics and wiring visible while the wheels turn),
//           then one arm IK cycle into a soil tray
//   drone   empty studio -> the drone built piece by piece -> material pass -> rotor spin-up, take-off,
//           banked figure eight, hover with an x-ray beat (frame plates ghosted), yaw turn, landing
//   field   greenhouse mission (FieldScene.cpp), decluttered, smoothed follow camera
//
// Capture (default, as in the V8 video): the whole OGEN editor window from the back buffer: menu and
// tool bars, Scene hierarchy, Settings, Inspector (following the part being placed / the vehicle in
// motion) and the Output dock on the Console, where the director logs its steps as [director] lines.
// --clean instead records Render::CaptureFrame: the tonemapped 3D view only, before any text or UI.
// Either way no captions, labels or cards are added anywhere in this pipeline. The build checks (empty first frame, one mover, approach length,
// final pose error) are written to <clip>.shots.txt and fail the run when violated.
#include "Director.h"

#include "BuildSequence.h"
#include "CeaSpec.h"
#include "DroneAssembly.h"
#include "FieldScene.h"
#include "Motion.h"
#include "RoverAssembly.h"
#include "StudioScene.h"

#include "Ogen/Assets/Assets.h"
#include "Ogen/Core/Log.h"
#include "Ogen/Framework/GameContext.h"
#include "Ogen/Framework/SceneManager.h"
#include "Ogen/Physics/Physics.h"
#include "Ogen/Render/Renderer.h"
#include "Ogen/Runtime/Application.h"
#include "Ogen/Scene/Components.h"
#include "Ogen/Scene/Scene.h"
#include "Ogen/UI/ImGuiLayer.h"

#include <imgui.h>
#include "Editor.h"
#include "EditorApp.h"

#include <glm/glm.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

namespace fs = std::filesystem;

namespace CeaVideo {
    namespace {
        using namespace Ogen;
        using Cea::StudioScene;
        using Cea::FieldScene;
        namespace S = Cea::Spec;
        namespace M = Cea::Motion;
        namespace RA = Cea::RoverAssembly;

        constexpr int FPS = 60;
        constexpr float DT = 1.0f / FPS;
        constexpr float PI = 3.14159265358979f;
        constexpr int INTRO = 45, HOLD = 40, PASS = 120, SETTLE = 30;
        constexpr int CLIP = 45 * FPS;        // every clip is exactly 45 s
        constexpr int END_MIN = 210;           // at least 3.5 s of unhurried ending after the last motion
        // rover arm cycle (s): deploy, probes down / hold / up, stow
        constexpr float ARM_DEPLOY = 1.8f, ARM_DOWN = 0.8f, ARM_HOLD = 1.2f, ARM_UP = 0.8f, ARM_STOW = 1.6f;
        constexpr float ARM_TOTAL = ARM_DEPLOY + ARM_DOWN + ARM_HOLD + ARM_UP + ARM_STOW;

        struct Cam { glm::vec3 target{ 0.0f }; float distance = 1.5f, yaw = 0.8f, pitch = -0.4f; };
        Cam Blend(const Cam& a, const Cam& b, float t) {
            Cam c;
            c.target = glm::mix(a.target, b.target, t);
            c.distance = std::exp(glm::mix(std::log(a.distance), std::log(b.distance), t));
            c.yaw = glm::mix(a.yaw, b.yaw, t);
            c.pitch = glm::mix(a.pitch, b.pitch, t);
            return c;
        }

        class Director : public ITestHarness {
        public:
            explicit Director(Options o) : m_opt(std::move(o)) {}
            void BeforeInput(GameContext&) override {}
            void AfterSimulation(GameContext& ctx) override;
            void AfterRender(GameContext& ctx) override;
            void AfterUnload(GameContext&) override { ClosePipe(); }
            void WriteReport() const override;
            bool Finished() const override { return m_finished; }
            int ExitCode() const override { return m_failed ? 1 : 0; }

        private:
            void Setup();
            void StudioFrame(StudioScene& s, int f);
            void RoverMotion(StudioScene& s, int f);
            void DroneMotion(StudioScene& s, int f);
            void FieldFrame(FieldScene& s, int f);
            void OpenTrack(const FieldScene& s);
            void SampleTrack(FieldScene& s);
            void CameraTo(const Cam& want, int frames);   // start a blend from the current pose
            void CameraStep(float drift);
            float Zoom() const { return m_opt.clean ? 1.0f : 0.85f; }   // the editor inset view is smaller: frame tighter
            void Note(const std::string& line) { m_log.push_back(std::to_string(m_frame) + "  " + line); Log::Info() << "[director] " << line; }
            void Fail(const std::string& why) { Log::Error() << "[cea] " << why; m_log.push_back("FAILED  " + why); m_failed = true; }
            void OpenPipe();
            void ClosePipe() { if (m_pipe) { _pclose(m_pipe); m_pipe = nullptr; } }

            Options m_opt;
            GameContext* m_ctx = nullptr;
            bool m_setup = false, m_finished = false, m_failed = false, m_recordNow = false;
            int m_warmup = 0, m_frame = 0, m_total = 0, m_lead = 2, m_tail = -1;   // lead: the director camera takes effect on the next frame
            FILE* m_pipe = nullptr;
            Render::FrameCapture m_capture;
            std::vector<std::string> m_log;

            // studio clips
            Cea::Build::Builder m_builder;
            Cea::Build::Checks m_checks;
            bool m_verified = false, m_firstChecked = false;
            std::vector<std::pair<int, Cea::Build::CamKey>> m_keys;
            size_t m_nextKey = 0;
            int m_buildEnd = 0, m_passStart = 0, m_motionStart = 0;
            Cam m_cam, m_camFrom, m_camTo;
            int m_camStart = 0, m_camFrames = 1;   // never 0: the blend divides by it
            // rover motion
            std::unique_ptr<M::RoverPath> m_path;
            M::SpeedProfile m_speed;
            M::SkidSteer m_skid;
            float m_lastS = 0.0f, m_lastHeading = 0.0f, m_lidar = 0.0f, m_lidarAngle = 0.0f;
            int m_driveStart = 0, m_driveEnd = 0, m_armStart = 0;
            RA::ArmPose m_armFrom{}, m_armTo{};
            glm::vec3 m_tray{ 0.0f };
            // drone motion
            M::DroneFlight m_flight;
            bool m_droneEnded = false;
            float m_rotorAngle[4] = { 0, 0, 0, 0 };
            // simulation track (--track): ground truth sampled from the scene on the frame that is captured
            std::ofstream m_track;
            std::string m_pendingTrack;
            // field camera
            glm::vec3 m_eye{ 0.0f }, m_target{ 0.0f };
            bool m_camInit = false;
            int m_side = 1;
            float m_flyYaw = 0.30f;
            int m_dockedFrame = -1;
            FieldScene::Phase m_lastPhase = FieldScene::Phase::Idle;
        };

        // ====================================================================== setup
        void Director::Setup() {
            Scene* scene = m_ctx->CurrentScene();
            Render::Settings().renderScale = 1.0f;
            Render::Settings().occlusionCulling = false;   // Hi-Z tests against the previous frame: no one-frame pops when parts appear
            UI::SetPanelsVisible(!m_opt.clean);
            if (!m_opt.clean) { Editor::ShowOutputTab(Editor::OutputTab::Console); ImGui::GetIO().MouseDrawCursor = false; }   // no simulated mouse: no cursor
            m_ctx->overlayVisible = false;
            m_ctx->crosshairVisible = false;
            m_ctx->physicsDebugDraw = false;
            Editor::Select(0);

            if (auto* s = dynamic_cast<StudioScene*>(scene)) {
                const bool rover = s->GetVehicle() == StudioScene::Vehicle::Rover;
                // ---- time budget: 45 s = intro + build + hold + material pass + settle + motion + ending
                int motion = 0;
                if (rover) {
                    // lane change to the soil tray: stop with the tray 0.40 m ahead and 0.20 m right of the rover centre
                    if (Entity tray = s->FindByName(StudioScene::TRAY)) m_tray = tray.WorldPosition() + glm::vec3(0.0f, 0.050f, 0.0f);
                    const glm::vec3 stop = glm::vec3(m_tray.x - 0.40f, 0.0f, m_tray.z - 0.20f);
                    m_path = std::make_unique<M::RoverPath>(glm::vec3(0.0f), stop.x, stop.z, -0.26f);
                    m_speed.length = m_path->Length();
                    m_speed.vmax = 0.32f;
                    m_speed.ramp = 1.3f;
                    motion = 70 + int(std::ceil(m_speed.Duration() * FPS)) + 24 + int(std::ceil(ARM_TOTAL * FPS)) + END_MIN;
                } else {
                    motion = int(std::ceil(m_flight.Duration() * FPS)) + END_MIN;
                }
                const int budget = CLIP - INTRO - HOLD - PASS - SETTLE - motion;
                const std::vector<Cea::Build::Step> base = rover ? Cea::Build::RoverSteps() : Cea::Build::DroneSteps();
                float pace = 1.0f;
                std::vector<Cea::Build::Step> steps = Cea::Build::Paced(base, pace);
                while (Cea::Build::ScheduleFrames(steps) > budget && pace > 0.30f) { pace -= 0.005f; steps = Cea::Build::Paced(base, pace); }
                if (Cea::Build::ScheduleFrames(steps) > budget) { Fail("the build does not fit the 45 s budget"); m_finished = true; return; }
                std::string error;
                if (!m_builder.Prepare(*s, s->Root(), s->FindByName(StudioScene::STAND), steps, INTRO, error)) {
                    Fail("build sequence rejected: " + error);
                    m_finished = true;
                    return;
                }
                m_keys = m_builder.CameraKeys();
                m_buildEnd = m_builder.EndFrame();
                m_passStart = m_buildEnd + HOLD;
                m_motionStart = m_passStart + PASS + SETTLE;
                if (rover) {
                    m_driveStart = m_motionStart + 70;
                    m_driveEnd = m_driveStart + int(std::ceil(m_speed.Duration() * FPS));
                    m_armStart = m_driveEnd + 24;
                }
                m_total = CLIP;
                char pacing[200];
                std::snprintf(pacing, sizeof(pacing), "timing: build pace %.3f, build %d frames, motion + ending %d frames (ending hold %d), clip %d frames",
                              pace, m_buildEnd - INTRO, CLIP - m_motionStart, CLIP - m_motionStart - (motion - END_MIN), CLIP);
                m_log.push_back(pacing);
                const auto& k0 = m_keys.empty() ? Cea::Build::CamKey{} : m_keys.front().second;
                m_cam = { k0.target, k0.distance * 1.08f, k0.yaw - 0.10f, k0.pitch };
                m_camFrom = m_camTo = m_cam;
                std::fprintf(stderr, "[cea] clip %s: build ends %d, motion %d, total %d frames (%.1f s)\n", m_opt.clip.c_str(), m_buildEnd, m_motionStart, m_total, m_total / 60.0f);
                for (const std::string& l : m_builder.Log()) m_log.push_back(l);
            } else if (auto* f = dynamic_cast<FieldScene*>(scene)) {
                f->timeScale = m_opt.missionSpeed;
                if (m_opt.realtime) f->takeoffScale = f->surveyScale = f->handoffScale = f->roverScale = f->timeScale = 1.0f;   // mission time = video time
                f->Play();
                m_total = m_opt.frames > 0 ? m_opt.frames : CLIP;   // the mission must be docked before this (unless realtime); the ending hold fills the rest
                if (!m_opt.track.empty()) OpenTrack(*f);
            } else {
                Fail("unknown scene");
                m_finished = true;
            }
        }

        // ====================================================================== camera
        void Director::CameraTo(const Cam& want, int frames) {
            m_camFrom = m_cam;
            m_camTo = want;
            m_camStart = m_frame;
            m_camFrames = std::max(1, frames);
        }
        void Director::CameraStep(float drift) {
            const float t = M::Smoother(float(m_frame - m_camStart) / float(m_camFrames));
            m_cam = Blend(m_camFrom, m_camTo, t);
            m_camTo.yaw += drift;   // slow continuous orbit while holding
            m_camFrom.yaw += drift;
            m_ctx->camera.SetOrbit(m_cam.target, m_cam.distance * Zoom(), m_cam.yaw, m_cam.pitch);
        }

        // ====================================================================== studio clips
        void Director::StudioFrame(StudioScene& s, int f) {
            if (f <= m_buildEnd) {
                m_builder.Apply(f);
                while (m_nextKey < m_keys.size() && m_keys[m_nextKey].first <= f) {
                    const auto& k = m_keys[m_nextKey].second;
                    const int next = m_nextKey + 1 < m_keys.size() ? m_keys[m_nextKey + 1].first : m_buildEnd;
                    CameraTo({ k.target, k.distance, k.yaw, k.pitch }, std::min(80, std::max(30, next - f)));
                    ++m_nextKey;
                }
                CameraStep(0.0007f);
                if (f == 0 && m_builder.Running().visibleAtStart >= 0 && !m_firstChecked) {
                    m_firstChecked = true;
                    Note("first frame: " + std::to_string(m_builder.Running().visibleAtStart) + " vehicle parts exist");
                    if (m_builder.Running().visibleAtStart != 0) Fail("vehicle parts exist on the first frame");
                }
                if (f == m_buildEnd) {
                    m_builder.Verify(m_checks);
                    m_verified = true;
                    char line[256];
                    std::snprintf(line, sizeof(line), "build complete: %d steps, %d meshes, %d wire runs; max movers %d; max approach %.3f m; worst position %.6f m; worst rotation %.5f rad; unplaced %d",
                                  m_checks.steps, m_checks.meshes, m_checks.wires, m_checks.maxMovers, m_checks.maxApproach, m_checks.worstPosition, m_checks.worstRotation, m_checks.unplaced);
                    Note(line);
                    if (!m_checks.Passed()) Fail("build checks failed");
                    const bool rover = s.GetVehicle() == StudioScene::Vehicle::Rover;
                    CameraTo(rover ? Cam{ { 0.0f, 0.30f, 0.0f }, 1.75f, 0.55f, -0.24f } : Cam{ { 0.0f, 0.12f, 0.0f }, 1.15f, 0.50f, -0.36f }, HOLD + PASS);
                }
                return;
            }
            if (f >= m_passStart && f < m_passStart + PASS) {
                if (f == m_passStart) Note("material pass");
                m_builder.MaterialPass(M::Smooth(float(f - m_passStart) / float(PASS - 1)));
            }
            if (f < m_motionStart) { CameraStep(0.0012f); return; }
            if (s.GetVehicle() == StudioScene::Vehicle::Rover) RoverMotion(s, f);
            else DroneMotion(s, f);
        }

        void Director::RoverMotion(StudioScene& s, int f) {
            const int t = f - m_motionStart;
            if (t == 0) { Note("live motion: LiDAR spin-up"); CameraTo({ { 0.25f, 0.18f, 0.0f }, 1.85f, 0.75f, -0.30f }, 90); }
            // LiDAR: spins up and keeps turning
            m_lidar = std::min(1.5f, m_lidar + DT * 1.0f);
            m_lidarAngle += m_lidar * 2.0f * PI * DT;
            if (Entity h = s.FindByName(RA::LIDAR_HEAD)) h.LocalTransform().rotation = glm::angleAxis(m_lidarAngle, glm::vec3(0, 1, 0));

            // drive: lane change along the path; wheel roll from each side's travelled distance
            Entity root = s.Root();
            if (f >= m_driveStart && f <= m_driveEnd) {
                if (f == m_driveStart) Note("drive: skid-steer lane change, " + std::to_string(m_path->Length()).substr(0, 4) + " m");
                const float sNow = m_speed.Distance(float(f - m_driveStart) * DT);
                glm::vec3 p;
                float heading;
                m_path->At(sNow, p, heading);
                m_skid.Advance(sNow - m_lastS, std::remainder(heading - m_lastHeading, 2.0f * PI));
                m_lastS = sNow;
                m_lastHeading = heading;
                root.LocalTransform().position = p;
                root.LocalTransform().rotation = M::Yaw(heading);
                float roll[4];
                m_skid.Roll(roll);
                RA::SetWheelRoll(s, roll);
                // x-ray beat: tub, lid and panels ghosted while the wheels turn
                const int len = m_driveEnd - m_driveStart, a = 60, b = len - 70;
                const std::vector<std::string> shell = { "Chassis tub", "Equipment deck", "Deck holes", "Deck fasteners", "Side service panel", "Front panel", "Bumpers" };
                if (f - m_driveStart >= a && f - m_driveStart <= b) {
                    const float in = M::Smooth(float(f - m_driveStart - a) / 30.0f), out = M::Smooth(float(b - (f - m_driveStart)) / 30.0f);
                    m_builder.SetGhost(shell, glm::mix(1.0f, 0.20f, std::min(in, out)));
                    if (f - m_driveStart == a) Note("x-ray: chassis shell ghosted");
                }
                if (f - m_driveStart == b + 1) m_builder.SetGhost(shell, 1.0f);
                // follow camera
                const glm::vec3 c = p + glm::vec3(0.05f, 0.17f, 0.0f);
                const float u = float(f - m_driveStart) / float(std::max(1, len));
                m_cam.target = glm::mix(m_cam.target, c, 0.08f);
                m_cam.distance = glm::mix(m_cam.distance, 1.55f, 0.02f);
                m_cam.yaw = glm::mix(m_cam.yaw, 0.75f - 0.55f * u, 0.03f);
                m_cam.pitch = glm::mix(m_cam.pitch, -0.36f, 0.03f);
                m_camFrom = m_camTo = m_cam;
                m_camStart = f;
                m_ctx->camera.SetOrbit(m_cam.target, m_cam.distance * Zoom(), m_cam.yaw, m_cam.pitch);
                return;
            }
            if (f < m_driveStart) { CameraStep(0.0008f); return; }

            // arm: deploy above the tray, probes down into the soil, hold, up, stow (inverse kinematics every frame)
            if (f == m_driveEnd + 1) {
                const glm::vec3 mid = (root.WorldPosition() + m_tray) * 0.5f;
                CameraTo({ mid + glm::vec3(0.0f, 0.24f, 0.0f), 1.50f, 0.30f, -0.20f }, 80);
            }
            if (f >= m_armStart) {
                const float at = float(f - m_armStart) * DT;
                const float probe0 = ARM_DEPLOY, probe1 = probe0 + ARM_DOWN + ARM_HOLD + ARM_UP, stow1 = probe1 + ARM_STOW;
                if (f == m_armStart) { Note("arm: IK deploy over the soil tray"); m_armFrom = RA::GetArm(s); if (!RA::SolveArm(s, m_tray + glm::vec3(0.0f, 0.05f, 0.0f), m_armTo)) Fail("arm cannot reach the tray"); }
                if (at < probe0) RA::SetArm(s, RA::Lerp(m_armFrom, m_armTo, M::Smooth(at / ARM_DEPLOY)));
                else if (at < probe1) {
                    const float t2 = at - probe0;
                    const float depth = t2 < ARM_DOWN ? M::Smooth(t2 / ARM_DOWN) : t2 < ARM_DOWN + ARM_HOLD ? 1.0f : 1.0f - M::Smooth((t2 - ARM_DOWN - ARM_HOLD) / ARM_UP);
                    RA::ArmPose pose;
                    if (RA::SolveArm(s, m_tray + glm::vec3(0.0f, 0.05f - (0.05f + S::PROBE_DEPTH) * depth, 0.0f), pose)) RA::SetArm(s, pose);
                    if (std::abs(t2 - ARM_DOWN) < 0.5f * DT) Note("arm: probes in the soil");
                } else if (at < stow1) {
                    if (std::abs(at - probe1) < 0.5f * DT) { m_armFrom = RA::GetArm(s); Note("arm: stow"); }
                    RA::SetArm(s, RA::Lerp(m_armFrom, RA::StowPose(), M::Smooth((at - probe1) / ARM_STOW)));
                }
                if (std::abs(at - stow1) < 0.5f * DT) {   // ending: slow hero orbit, LiDAR still turning
                    Note("ending: hero orbit");
                    CameraTo({ root.WorldPosition() + glm::vec3(0.05f, 0.27f, 0.0f), 1.85f, 1.10f, -0.24f }, 150);
                }
                if (at > stow1) { CameraStep(0.0018f); return; }
            }
            CameraStep(0.0006f);
            (void)t;
        }

        void Director::DroneMotion(StudioScene& s, int f) {
            const float t = float(f - m_motionStart) * DT;
            Entity root = s.Root();
            if (f == m_motionStart) Note("live motion: rotor spin-up, take-off, figure eight, hover, yaw turn, landing");
            root.LocalTransform().position = m_flight.Position(t);
            root.LocalTransform().rotation = m_flight.Attitude(t);
            const float rev = m_flight.RotorSpeed(t);
            for (int i = 0; i < 4; ++i) m_rotorAngle[i] += (i % 2 ? 1.0f : -1.0f) * rev * 2.0f * PI * DT;
            Cea::DroneAssembly::SetRotors(s, m_rotorAngle, M::Smooth((rev - 5.0f) / 4.0f));

            const float t3 = M::DroneFlight::SPINUP + M::DroneFlight::TAKEOFF + M::DroneFlight::EIGHT;
            const float hover0 = t3, hover1 = t3 + M::DroneFlight::HOVER;
            const std::vector<std::string> shell = { "Top plate", "Frame screws", "Mounting plate", "Blue foam dampers" };
            if (t >= hover0 + 0.3f && t <= hover1 + 0.6f) {
                const float in = M::Smooth((t - hover0 - 0.3f) / 0.5f), out = M::Smooth((hover1 + 0.6f - t) / 0.5f);
                m_builder.SetGhost(shell, glm::mix(1.0f, 0.20f, std::min(in, out)));
                if (std::abs(t - hover0 - 0.3f) < 0.5f * DT) Note("x-ray: frame plates ghosted in the hover");
            } else if (t > hover1 + 0.6f && t < hover1 + 0.6f + 2.0f * DT) m_builder.SetGhost(shell, 1.0f);

            // ending: landed and spun down: slow hero orbit
            if (t >= m_flight.Duration()) {
                if (!m_droneEnded) { m_droneEnded = true; Note("ending: hero orbit"); CameraTo({ { 0.0f, 0.12f, 0.0f }, 1.30f, m_cam.yaw + 0.25f, -0.30f }, 150); }
                CameraStep(0.0018f);
                return;
            }
            // camera: wide while it flies the eight, close in the hover, settle after landing
            const glm::vec3 p = root.WorldPosition();
            Cam want;
            if (t < M::DroneFlight::SPINUP) want = { { 0.0f, 0.12f, 0.0f }, 1.25f, 0.60f, -0.30f };
            else if (t < t3) want = { glm::vec3(p.x * 0.75f, p.y - 0.03f, p.z * 0.75f), 1.60f, 0.60f + 0.25f * std::sin(0.4f * t), -0.16f };
            else if (t < hover1 + M::DroneFlight::TURN) want = { p, 1.05f, 0.80f, -0.55f };
            else want = { glm::vec3(p.x, 0.85f * p.y + 0.06f, p.z), 1.45f, 0.95f, -0.30f };   // landing: keep the whole drone in frame
            m_cam.target = glm::mix(m_cam.target, want.target, 0.09f);
            m_cam.distance = glm::mix(m_cam.distance, want.distance, 0.025f);
            m_cam.yaw = glm::mix(m_cam.yaw, want.yaw, 0.02f);
            m_cam.pitch = glm::mix(m_cam.pitch, want.pitch, 0.025f);
            m_camFrom = m_camTo = m_cam;
            m_camStart = f;
            m_ctx->camera.SetOrbit(m_cam.target, m_cam.distance, m_cam.yaw, m_cam.pitch);   // flight: full distance (keeps the eight in frame)
        }

        // ====================================================================== field
        void Director::FieldFrame(FieldScene& s, int) {
            using P = FieldScene::Phase;
            s.Tick(DT);   // the mission runs on the director's clock
            const P phase = s.GetPhase();
            if (phase != m_lastPhase) {
                const char* names[] = { "idle", "take-off", "survey", "land", "handoff", "depart", "drive", "deploy", "measure", "stow", "return", "park", "docked" };
                Note(std::string("phase ") + names[int(phase)] + "  samples " + std::to_string(s.SamplesTaken()));
                m_lastPhase = phase;
            }
            auto pos = [&](const char* name) { Entity e = s.FindByName(name); return e ? e.WorldPosition() : glm::vec3(0.0f); };
            const bool flying = phase <= P::Land;
            const bool handoff = phase == P::Handoff;
            const glm::vec3 v = flying ? pos(FieldScene::DRONE) : pos(FieldScene::ROVER);
            // the camera stays inside the greenhouse on the long wall farther from the vehicle (with hysteresis)
            if (v.z > 0.35f) m_side = -1;
            else if (v.z < -0.35f) m_side = 1;
            const glm::vec3 anchor{ v.x * 0.6f, 0.0f, 1.85f * float(m_side) };
            glm::vec3 dir = anchor - glm::vec3(v.x, 0.0f, v.z);
            dir = glm::length(dir) > 1e-3f ? glm::normalize(dir) : glm::vec3(0.0f, 0.0f, float(m_side));
            const bool working = phase == P::Deploy || phase == P::Measure || phase == P::Stow;
            const float reach = flying ? 2.0f : handoff ? 2.6f : working ? 1.30f : 1.85f;
            const float up = flying ? 0.30f : handoff ? 1.4f : working ? 0.80f : 1.05f;
            glm::vec3 eye = v + dir * reach + glm::vec3(0.0f, up, 0.0f);
            glm::vec3 target = v + glm::vec3(0.0f, flying ? -0.45f : 0.22f, 0.0f);   // flying: beds under the drone in frame
            if (handoff) target = glm::mix(pos(FieldScene::DRONE), pos(FieldScene::ROVER), 0.5f) + glm::vec3(0.0f, 0.15f, 0.0f);   // crane between the pad and the bay
            if (phase == P::Docked) {   // ending: from inside, the west end with the drone on its pad and the rover in its bay, a slow move in
                if (m_dockedFrame < 0) m_dockedFrame = m_frame;
                const float u = M::Smooth(float(m_frame - m_dockedFrame) / 300.0f);
                target = glm::vec3(-2.50f, 0.20f, 0.37f);
                eye = glm::mix(glm::vec3(1.45f, 1.75f, 0.40f), glm::vec3(0.95f, 1.50f, 0.40f), u);
            } else if (flying) {   // chase orbit: 1.7 m from the drone on the side away from it, 20 degrees down; swings only when the drone changes side
                const float yawWant = m_side > 0 ? 0.30f : PI - 0.30f;
                if (!m_camInit) m_flyYaw = yawWant;
                m_flyYaw += std::remainder(yawWant - m_flyYaw, 2.0f * PI) * (1.0f - std::exp(-DT * 3.0f));
                const float pitch = -0.36f, dist = 1.7f;
                target = v + glm::vec3(0.0f, -0.08f, 0.0f);
                eye = target + glm::vec3(std::sin(m_flyYaw) * std::cos(pitch), -std::sin(pitch), std::cos(m_flyYaw) * std::cos(pitch)) * dist;
            } else eye = glm::clamp(eye, glm::vec3(-2.85f, 0.35f, -1.82f), glm::vec3(2.85f, 2.1f, 1.82f));
            if (!m_camInit) { m_eye = eye; m_target = target; m_camInit = true; }
            if (phase == P::Docked && m_dockedFrame < 0) m_dockedFrame = m_frame;
            const float k = 1.0f - std::exp(-DT * (flying ? 20.0f : phase == P::Docked ? 1.6f : 3.5f));   // fast mission playback: the camera keeps up
            m_eye = glm::mix(m_eye, eye, k);
            m_target = glm::mix(m_target, target, 1.0f - std::exp(-DT * (flying ? 32.0f : 5.0f)));
            CameraController& cam = m_ctx->camera;
            cam.LookAt(m_eye, m_target);
            cam.SetOrbit(m_target, glm::length(m_eye - m_target), cam.GetYaw(), cam.GetPitch());
            if (s.Done() && m_tail < 0) { m_tail = std::max(60, m_total - m_frame);   // ending hold to exactly 45 s
                 Note("mission complete: samples " + std::to_string(s.SamplesTaken()) + ", path failures " + std::to_string(s.PathFailures())); }
            SampleTrack(s);
        }

        // ====================================================================== simulation track
        // A deterministic text record of what the scene did, one line per captured video frame, written
        // next to the video so the telemetry shown elsewhere can be checked against the very frames it
        // belongs to. Nothing here is estimated: every value is read from the scene's own state (or from
        // Physics::Raycast against its static colliders for the LiDAR ranges). Y-up OGEN units (metres).
        //   S frame mission_t phase  rover_xyz(world)  heading speed wheelL wheelR  arm_q1..q4  drone_xyz  drone_quat_wxyz
        //   L frame mission_t n  origin_xyz  heading  range_0 .. range_n-1     (-1 = no return; angle i * 2pi / n, ccw from the rover's forward)
        // mission_t is FieldScene::MissionTime(): simulated seconds (with --realtime, video time).
        void Director::OpenTrack(const FieldScene& s) {
            fs::create_directories(fs::path(m_opt.track).parent_path());
            m_track.open(m_opt.track, std::ios::trunc);
            m_track << "# cea-ogen-track v1\n# clip field  fps " << FPS << "  frames " << m_total << "  realtime " << (m_opt.realtime ? 1 : 0)
                    << "  time-scales " << s.takeoffScale << ' ' << s.surveyScale << ' ' << s.handoffScale << ' ' << s.roverScale << ' ' << s.timeScale << "\n"
                    << "# frame = captured video frame index; mission_t in simulated seconds; units metres; OGEN frame Y-up (forward = cos h, 0, -sin h)\n"
                    << "# lidar: 2D scan, 720 rays, max range 8 m, Physics::Raycast against static colliders from the LiDAR head, every 6th frame, rover phases only\n"
                    << "# phases: 0 idle 1 take-off 2 survey 3 land 4 handoff 5 depart 6 drive 7 deploy 8 measure 9 stow 10 return 11 park 12 docked\n";
            if (!m_track) { Fail("cannot write track " + m_opt.track); m_finished = true; }
        }

        void Director::SampleTrack(FieldScene& s) {
            m_pendingTrack.clear();
            if (!m_track.is_open()) return;
            using P = FieldScene::Phase;
            Entity rover = s.FindByName(FieldScene::ROVER), drone = s.FindByName(FieldScene::DRONE);
            if (!rover || !drone) return;
            const glm::vec3 rp = rover.WorldPosition(), dp = drone.WorldPosition();
            const glm::quat dq = drone.WorldRotation();
            const RA::ArmPose arm = RA::GetArm(s);
            const P phase = s.GetPhase();
            std::ostringstream o;
            o.precision(9);
            o << "S " << m_frame << ' ' << s.MissionTime() << ' ' << int(phase) << ' ' << rp.x << ' ' << rp.y << ' ' << rp.z << ' ' << s.RoverHeading() << ' ' << s.RoverSpeed()
              << ' ' << s.WheelLeftDistance() << ' ' << s.WheelRightDistance() << ' ' << arm.q[0] << ' ' << arm.q[1] << ' ' << arm.q[2] << ' ' << arm.q[3]
              << ' ' << dp.x << ' ' << dp.y << ' ' << dp.z << ' ' << dq.w << ' ' << dq.x << ' ' << dq.y << ' ' << dq.z << '\n';
            if (m_frame % 6 == 0 && phase >= P::Depart && phase <= P::Return && Physics::IsInitialized()) {
                if (Entity head = s.FindByName(RA::LIDAR_HEAD)) {
                    const glm::vec3 origin = head.WorldPosition();
                    const float h = s.RoverHeading();
                    constexpr int N = 720;
                    o << "L " << m_frame << ' ' << s.MissionTime() << ' ' << N << ' ' << origin.x << ' ' << origin.y << ' ' << origin.z << ' ' << h;
                    for (int i = 0; i < N; ++i) {
                        const float a = h + 2.0f * PI * float(i) / float(N);
                        const auto hit = Physics::Raycast(origin, glm::vec3(std::cos(a), 0.0f, -std::sin(a)), 8.0f);
                        o << ' ' << (hit ? hit->distance : -1.0f);
                    }
                    o << '\n';
                }
            }
            m_pendingTrack = o.str();
        }

        // ====================================================================== frame loop
        void Director::AfterSimulation(GameContext& ctx) {
            m_ctx = &ctx;
            m_recordNow = false;
            if (m_finished || !ctx.CurrentScene()) return;
            if (!m_setup) {
                if (++m_warmup < 30) return;   // scene build, nav grid, shaders
                Setup();
                m_setup = true;
                if (m_finished) return;
                OpenPipe();
            }
            UI::SetPanelsVisible(!m_opt.clean);
            ctx.overlayVisible = false;
            ctx.crosshairVisible = false;
            Scene* scene = ctx.CurrentScene();
            Entity focus;
            if (auto* s = dynamic_cast<StudioScene*>(scene)) {
                StudioFrame(*s, m_frame);
                focus = m_frame <= m_buildEnd ? m_builder.Focus() : s->Root();   // inspector: the part coming in, then the vehicle
            } else if (auto* f = dynamic_cast<FieldScene*>(scene)) {
                FieldFrame(*f, m_frame);
                focus = f->FindByName(f->GetPhase() <= FieldScene::Phase::Land ? FieldScene::DRONE : FieldScene::ROVER);
            }
            if (!m_opt.clean && focus && Editor::SelectedEntity() != focus.Id() + 1) Editor::Select(focus.Id() + 1);
            m_recordNow = true;
        }

        void Director::AfterRender(GameContext&) {
            if (!m_recordNow) return;
            m_recordNow = false;
            if (m_lead > 0) { --m_lead; return; }   // the director's camera takes effect on the next frame
            const bool want = !m_opt.preview || (m_frame >= m_opt.from && m_frame % m_opt.previewEvery == 0);
            if (want && (m_opt.clean ? Render::CaptureFrame(m_capture) : Render::CaptureBackbuffer(m_capture))) {
                if (m_capture.width != 1920 || m_capture.height != 1080) {
                    Fail("captured " + std::to_string(m_capture.width) + "x" + std::to_string(m_capture.height) + " (expected 1920x1080)");
                    m_finished = true;
                    return;
                }
                if (m_opt.preview) {
                    Assets::Image img;
                    img.width = m_capture.width;
                    img.height = m_capture.height;
                    img.rgba.resize(m_capture.rgba.size());
                    for (int y = 0; y < img.height; ++y)
                        std::copy_n(&m_capture.rgba[size_t(img.height - 1 - y) * img.width * 4], size_t(img.width) * 4, &img.rgba[size_t(y) * img.width * 4]);
                    char name[96];
                    std::snprintf(name, sizeof(name), "/%s_%05d.png", m_opt.clip.c_str(), m_frame);
                    Assets::WritePng(m_opt.output + name, img);
                } else if (m_pipe) std::fwrite(m_capture.rgba.data(), 1, m_capture.rgba.size(), m_pipe);
                if (m_track.is_open() && !m_pendingTrack.empty()) m_track << m_pendingTrack;
            }
            ++m_frame;
            if (m_tail > 0 && --m_tail == 0) m_finished = true;
            if (m_opt.preview && m_opt.stop >= 0 && m_frame > m_opt.stop) m_finished = true;
            if (m_frame >= m_total && m_tail < 0) {
                if (m_opt.clip == "field" && !m_opt.realtime) Fail("mission did not dock within 45 s");
                else if (m_opt.clip == "field") Note("clip length reached before the mission docked");
                m_finished = true;
            }
            if (m_finished) ClosePipe();
        }

        void Director::OpenPipe() {
            fs::create_directories(m_opt.output);
            if (m_opt.preview) return;
            const fs::path file = fs::path(m_opt.output) / (m_opt.clip + ".mp4");
            const std::string cmd = "ffmpeg -y -loglevel error -f rawvideo -pix_fmt rgba -s 1920x1080 -framerate 60 -i - -vf vflip "
                                    "-c:v libx264 -preset slow -crf 14 -pix_fmt yuv420p -r 60 \"" + file.string() + "\"";
            m_pipe = _popen(cmd.c_str(), "wb");
            if (!m_pipe) { Fail("ffmpeg did not start (is it on PATH?)"); m_finished = true; return; }
            std::fprintf(stderr, "[cea] recording -> %s\n", file.string().c_str());
        }

        void Director::WriteReport() const {
            std::ofstream out(fs::path(m_opt.output) / (m_opt.clip + (m_opt.preview ? ".preview" : "") + ".shots.txt"));
            out << "CEA Kinematics director: clip " << m_opt.clip << ", " << m_frame << " frames at 60 fps (" << m_frame / double(FPS) << " s)\n";
            out << (m_opt.clean ? "capture: Render::CaptureFrame (3D view only)" : "capture: editor window (back buffer: panels, inspector, console)") << "; no captions in this pipeline\n";
            if (m_verified) out << "checks: " << (m_checks.Passed() ? "PASSED" : "FAILED") << "\n";
            out << "frame  event\n";
            for (const std::string& l : m_log) out << l << "\n";
        }
    }

    int Record(const Options& options) {
        Editor::Launch launch;
        launch.app.windowTitle = "CEA Kinematics - OGEN";
        launch.app.windowWidth = 1920;
        launch.app.windowHeight = 1080;
        launch.app.vsync = false;
        launch.app.deterministic = true;
        launch.app.hiddenWindow = true;
        launch.app.runDirectory = (fs::path(options.output) / "run" / options.clip).string();
        launch.app.initialScene = options.clip == "rover" ? "RoverStudio" : options.clip == "drone" ? "DroneStudio" : "Field";
        launch.ui = !options.clean;   // the editor UI (default) or the 3D view only
        Editor::AddAssetDirectory(options.assets);
        Editor::AddAssetDirectory(options.engineAssets);
        Editor::AppConfig config;
        config.insetViewport = !options.clean;   // editor layout: the 3D view between the panels
        config.playOnLoad = [](const std::string&) { return false; };   // edit mode (as in the V8 video): the director moves everything, nothing needs Play
        Editor::Configure(config);
        Editor::Host host;
        host.registerScenes = [](SceneManager& scenes) {
            Cea::RegisterStudioScenes(scenes);
            Cea::RegisterFieldScene(scenes);
        };
        return Editor::Run(launch, host, std::make_unique<Director>(options));
    }
}
