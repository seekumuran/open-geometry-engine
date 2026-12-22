// 1.1 release checks: the generated public version header, scene format version 2 (every
// component stored, stable ids, migration from version 1), entity / component JSON and snapshots.
#include "TestFramework.h"

#include "Ogen/AI/Navigation.h"
#include "Ogen/Animation/Animation.h"
#include "Ogen/Framework/GameplayComponents.h"
#include "Ogen/Scene/Scene.h"
#include "Ogen/Scene/SceneSerializer.h"
#include "Ogen/Script/Script.h"
#include "Ogen/VFX/VFX.h"
#include "Ogen/Version.h"
#include "Ogen/World/Terrain.h"

#include <cmath>
#include <limits>
#include <string>
#include <vector>

using namespace Ogen;

// ============================================================================ version
TEST_CASE("Version: Ogen/Version.h reports the CMake project version") {
    // OGEN_EXPECTED_* come from project(OGEN VERSION ...) through the test target's definitions.
    CHECK(OGEN_VERSION_MAJOR == OGEN_EXPECTED_MAJOR);
    CHECK(OGEN_VERSION_MINOR == OGEN_EXPECTED_MINOR);
    CHECK(OGEN_VERSION_PATCH == OGEN_EXPECTED_PATCH);
    CHECK(std::string(OGEN_VERSION_STRING) == OGEN_EXPECTED_STRING);
    CHECK(std::string(OGEN_VERSION_STRING) == std::to_string(OGEN_VERSION_MAJOR) + "." + std::to_string(OGEN_VERSION_MINOR) + "." + std::to_string(OGEN_VERSION_PATCH));
    CHECK(OGEN_VERSION == OGEN_VERSION_MAJOR * 10000 + OGEN_VERSION_MINOR * 100 + OGEN_VERSION_PATCH);
}

// ============================================================================ what a save does not keep
TEST_CASE("SceneSerializer: UnsavedComponents is empty when every component is stored") {
    Scene scene("Stored");
    Entity e = scene.CreateEntity("Box");
    e.Add<MeshRenderer>(MeshRenderer{ "Cube", "" });
    e.Add<Light>();
    scene.CreateEntity("Camera").Add<Camera>();
    scene.CreateEntity("J").Add<Joint>();
    scene.CreateEntity("Lua").Add<Script>();
    scene.CreateEntity("Target").Add<Health>();   // data only: stored
    CHECK(SceneSerializer::UnsavedComponents(scene).empty());
}

TEST_CASE("SceneSerializer: UnsavedComponents reports only C++ callbacks") {
    Scene scene("Callbacks");
    scene.CreateEntity("Dying").Add<Health>().onDeath = [](GameContext&, Entity, Entity) {};
    scene.CreateEntity("Button").Add<Interactable>().onInteract = [](GameContext&, Entity, Entity) {};
    const std::vector<SceneSerializer::UnsavedComponent> lost = SceneSerializer::UnsavedComponents(scene);
    CHECK(lost.size() == 2);
    CHECK(lost.size() == 2 && lost[0].type.find("Health.onDeath") == 0 && lost[0].count == 1);
    CHECK(lost.size() == 2 && lost[1].type.find("Interactable.onInteract") == 0 && lost[1].count == 1);
}

// ============================================================================ format version 2
namespace {
    void FullScene(Scene& s) {
        Entity a = s.CreateEntity("Arm");
        a.Get<Transform>().position = glm::vec3(1, 2, 3);
        a.Add<MeshRenderer>(MeshRenderer{ "Cube", "" });
        Collider c;
        c.shape.halfExtents = glm::vec3(0.2f, 1.0f, 0.2f);
        a.Add<Collider>(c);
        a.Add<Rigidbody>().mass = 3.0f;
        Joint j;
        j.type = Physics::JointType::Hinge;
        j.connectedTo = "Base";
        j.axis = glm::vec3(0, 0, 1);
        j.enableLimits = true;
        j.upperLimit = 1.2f;
        a.Add<Joint>(j);
        Entity base = s.CreateEntity("Base");
        a.SetParent(base, false);
        Script sc;
        sc.source = "function on_update(dt) end";
        base.Add<Script>(sc);
        Entity nav = s.CreateEntity("Nav");
        nav.Add<NavigationSurface>().desc.cellSize = 0.1f;
        nav.Add<NavAgent>().maxSpeed = 0.7f;
        Entity t = s.CreateEntity("Ground");
        t.Add<Terrain>().generator.seed = 42;
        t.Add<FoliageScatter>().scatter.count = 17;
        Entity v = s.CreateEntity("Fx");
        v.Add<Decal>().pattern = Render::DecalPattern::Hazard;
        v.Add<Trail>().lifetime = 2.5f;
        v.Add<Beam>().target = "Base";
        v.Add<OrbitPath>().radiusX = 4.0f;
        Entity m = s.CreateEntity("Walker");
        m.Add<SkinnedModel>().path = "models/walker.glb";
        CameraPath cp;
        cp.points = { { 0, 1, 0 }, { 2, 1, 0 }, { 2, 1, 2 } };
        cp.duration = 7.0f;
        m.Add<CameraPath>(cp);
        m.Add<Health>().max = 250.0f;
        m.Add<Interactable>().prompt = "open";
    }
}

TEST_CASE("SceneSerializer v2: every component round-trips; ids are kept") {
    Scene a("Full");
    FullScene(a);
    const std::string json = SceneSerializer::ToJson(a);
    CHECK(json.find("\"version\": 2") != std::string::npos);
    Scene b("Full");
    std::string error;
    CHECK(SceneSerializer::FromJson(b, json, &error));
    CHECK(error.empty());
    CHECK(SceneSerializer::ToJson(b) == json);                                       // lossless
    CHECK(b.FindByName("Arm").GetGuid() == a.FindByName("Arm").GetGuid());           // stable identity
    CHECK(b.FindByName("Arm").GetParent() == b.FindByName("Base"));
    CHECK(b.FindByName("Arm").Get<Joint>().type == Physics::JointType::Hinge && b.FindByName("Arm").Get<Joint>().connectedTo == "Base");
    CHECK(std::fabs(b.FindByName("Nav").Get<NavAgent>().maxSpeed - 0.7f) < 1e-6f);
    CHECK(b.FindByName("Ground").Get<Terrain>().generator.seed == 42 && b.FindByName("Ground").Get<FoliageScatter>().scatter.count == 17);
    CHECK(b.FindByName("Fx").Get<Decal>().pattern == Render::DecalPattern::Hazard);
    CHECK(b.FindByName("Walker").Get<CameraPath>().points.size() == 3 && b.FindByName("Walker").Get<SkinnedModel>().path == "models/walker.glb");
    CHECK(std::fabs(b.FindByName("Walker").Get<Health>().max - 250.0f) < 1e-6f && b.FindByName("Walker").Get<Interactable>().prompt == "open");
    CHECK(SceneSerializer::UnsavedComponents(b).empty());
}

TEST_CASE("SceneSerializer v2: version 1 files load (migration) and get new ids") {
    const std::string v1 = R"({"format":"ogen-scene","version":1,"name":"Old","materials":{},
        "entities":[{"name":"Root","parent":-1,"transform":{"position":[1,0,0],"rotation":[1,0,0,0],"scale":[1,1,1]},
                     "meshRenderer":{"mesh":"Sphere","material":"","uvScale":[1,1],"visible":true,"castShadows":true}},
                    {"name":"Child","parent":0,"transform":{"position":[0,2,0]}}]})";
    Scene s("Old");
    std::string error;
    CHECK(SceneSerializer::FromJson(s, v1, &error));
    CHECK(s.EntityCount() == 2);
    Entity root = s.FindByName("Root"), child = s.FindByName("Child");
    CHECK(root && child && child.GetParent() == root && root.Get<MeshRenderer>().mesh == "Sphere");
    CHECK(root.GetGuid() != 0 && child.GetGuid() != 0 && root.GetGuid() != child.GetGuid());
    const std::string rewritten = SceneSerializer::ToJson(s);
    CHECK(rewritten.find("\"version\": 2") != std::string::npos && rewritten.find("\"id\"") != std::string::npos);
    Scene t("NoVersion");   // no version key at all = version 1
    CHECK(SceneSerializer::FromJson(t, R"({"format":"ogen-scene","entities":[{"name":"A"}]})", &error) && t.EntityCount() == 1);
}

TEST_CASE("SceneSerializer v2: a damaged component value or duplicate id changes nothing") {
    Scene s("Keep");
    s.CreateEntity("Survivor");
    std::string error;
    const std::string badValue = R"({"format":"ogen-scene","version":2,"entities":[{"id":"00000000000000aa","name":"X","light":{"intensity":"bright"}}]})";
    CHECK(!SceneSerializer::FromJson(s, badValue, &error) && !error.empty() && s.FindByName("Survivor"));
    const std::string duplicate = R"({"format":"ogen-scene","version":2,"entities":[{"id":"00000000000000aa","name":"X"},{"id":"00000000000000aa","name":"Y"}]})";
    CHECK(!SceneSerializer::FromJson(s, duplicate, &error) && error.find("duplicate") != std::string::npos && s.FindByName("Survivor"));
    CHECK(!SceneSerializer::FromJson(s, R"({"format":"ogen-scene","version":3,"entities":[]})", &error) && s.FindByName("Survivor"));
    CHECK(!SceneSerializer::FromJson(s, R"({"format":"ogen-scene","version":2,"entities":[{"id":"xyz"}]})", &error) && s.FindByName("Survivor"));
}

TEST_CASE("SceneSerializer: scene resource budgets reject oversized and deeply nested JSON") {
    Scene scene("Keep");
    Entity survivor = scene.CreateEntity("Survivor");
    const uint64_t survivorGuid = survivor.GetGuid();
    std::string error;

    const std::string oversized(SceneSerializer::MAX_SCENE_JSON_BYTES + 1, ' ');
    CHECK(!SceneSerializer::FromJson(scene, oversized, &error));
    CHECK(error.find("maximum size") != std::string::npos);
    CHECK(scene.EntityCount() == 1 && scene.FindByGuid(survivorGuid) == survivor);

    std::string deeplyNested = "{";
    deeplyNested.append(SceneSerializer::MAX_SCENE_JSON_DEPTH, '[');
    deeplyNested.append(SceneSerializer::MAX_SCENE_JSON_DEPTH, ']');
    deeplyNested += "}";
    CHECK(!SceneSerializer::FromJson(scene, deeplyNested, &error));
    CHECK(error.find("nesting") != std::string::npos);
    CHECK(scene.EntityCount() == 1 && scene.FindByGuid(survivorGuid) == survivor);
}

TEST_CASE("SceneSerializer: entity and material budgets are enforced before scene mutation") {
    Scene scene("Keep");
    Entity survivor = scene.CreateEntity("Survivor");
    const uint64_t survivorGuid = survivor.GetGuid();
    std::string entities = R"({"format":"ogen-scene","version":2,"entities":[)";
    for (size_t i = 0; i <= SceneSerializer::MAX_SCENE_ENTITIES; ++i) {
        if (i) entities += ',';
        entities += R"({"name":"E"})";
    }
    entities += "]}";
    std::string error;
    CHECK(!SceneSerializer::FromJson(scene, entities, &error));
    CHECK(error.find("entities") != std::string::npos);
    CHECK(scene.EntityCount() == 1 && scene.FindByGuid(survivorGuid) == survivor);

    std::string materials = R"({"format":"ogen-scene","version":2,"entities":[],"materials":{)";
    for (size_t i = 0; i <= SceneSerializer::MAX_SCENE_MATERIALS; ++i) {
        if (i) materials += ',';
        materials += R"("M)" + std::to_string(i) + R"(": {})";
    }
    materials += "}}";
    CHECK(!SceneSerializer::FromJson(scene, materials, &error));
    CHECK(error.find("materials") != std::string::npos);
    CHECK(scene.EntityCount() == 1 && scene.FindByGuid(survivorGuid) == survivor);
}

TEST_CASE("SceneSerializer: writer rejects scenes beyond the entity budget") {
    Scene scene("Oversized");
    for (size_t i = 0; i <= SceneSerializer::MAX_SCENE_ENTITIES; ++i)
        scene.CreateEntity("E");
    bool rejected = false;
    try {
        (void)SceneSerializer::ToJson(scene, false);
    } catch (const std::exception&) {
        rejected = true;
    }
    CHECK(rejected);
}

TEST_CASE("SceneSerializer: component instance budget is enforced") {
    Scene scene("Keep");
    Entity survivor = scene.CreateEntity("Survivor");
    const uint64_t survivorGuid = survivor.GetGuid();
    const std::vector<std::string> keys = {
        "meshRenderer", "light", "camera", "collider", "rigidbody", "joint",
        "audioSource", "forceField", "particleSystem", "softBody", "script",
        "navigationSurface", "navAgent", "terrain", "foliageScatter", "decal",
        "trail", "beam", "orbitPath", "skinnedModel", "cameraPath", "health",
        "interactable", "cadModel"
    };
    std::string document = R"({"format":"ogen-scene","version":2,"entities":[)";
    const size_t entityCount = SceneSerializer::MAX_SCENE_COMPONENTS / keys.size() + 1;
    for (size_t i = 0; i < entityCount; ++i) {
        if (i) document += ',';
        document += "{";
        for (size_t k = 0; k < keys.size(); ++k) {
            if (k) document += ',';
            document += "\"" + keys[k] + "\":{}";
        }
        document += "}";
    }
    document += "]}";
    std::string error;
    CHECK(!SceneSerializer::FromJson(scene, document, &error));
    CHECK(error.find("components") != std::string::npos);
    CHECK(scene.EntityCount() == 1 && scene.FindByGuid(survivorGuid) == survivor);
}

TEST_CASE("SceneSerializer: writer rejects non-finite in-memory values") {
    Scene scene("Invalid");
    scene.CreateEntity("Bad").Add<Rigidbody>().mass = std::numeric_limits<float>::infinity();
    bool rejected = false;
    try {
        (void)SceneSerializer::ToJson(scene, false);
    } catch (const std::exception&) {
        rejected = true;
    }
    CHECK(rejected);
}

TEST_CASE("SceneSerializer: numeric values must be finite and fit their destination types") {
    Scene scene("Keep");
    Entity survivor = scene.CreateEntity("Survivor");
    std::string error;

    const std::string floatOverflow = R"({"format":"ogen-scene","version":2,"entities":[
        {"name":"Bad","rigidbody":{"mass":1e100}}]})";
    CHECK(!SceneSerializer::FromJson(scene, floatOverflow, &error));
    CHECK(!scene.FindByName("Bad") && scene.FindByName("Survivor"));

    const std::string integerOverflow = R"({"format":"ogen-scene","version":2,"entities":[
        {"name":"Bad","collider":{"indices":[4294967296]}}]})";
    CHECK(!SceneSerializer::FromJson(scene, integerOverflow, &error));
    CHECK(!scene.FindByName("Bad") && scene.FindByName("Survivor"));

    const std::string fractionalIndex = R"({"format":"ogen-scene","version":2,"entities":[
        {"name":"Bad","collider":{"indices":[1.5]}}]})";
    CHECK(!SceneSerializer::FromJson(scene, fractionalIndex, &error));
    CHECK(!scene.FindByName("Bad") && scene.FindByName("Survivor"));
}

TEST_CASE("SceneSerializer: cyclic parent graphs are rejected without changing the open scene") {
    Scene scene("Keep");
    Entity survivor = scene.CreateEntity("Survivor");
    survivor.Get<Transform>().position = glm::vec3(7, 8, 9);
    const uint64_t survivorGuid = survivor.GetGuid();
    std::string error;

    const std::string twoNodeCycle = R"({"format":"ogen-scene","version":2,"entities":[
        {"name":"A","parent":1},{"name":"B","parent":0}]})";
    CHECK(!SceneSerializer::FromJson(scene, twoNodeCycle, &error));
    CHECK(error.find("cycle") != std::string::npos);
    CHECK(scene.EntityCount() == 1 && scene.FindByGuid(survivorGuid) == survivor);
    CHECK(survivor.Get<Transform>().position == glm::vec3(7, 8, 9));

    const std::string longerCycle = R"({"format":"ogen-scene","version":2,"entities":[
        {"name":"A","parent":1},{"name":"B","parent":2},{"name":"C","parent":0}]})";
    CHECK(!SceneSerializer::FromJson(scene, longerCycle, &error));
    CHECK(error.find("cycle") != std::string::npos);
    CHECK(scene.EntityCount() == 1 && scene.FindByGuid(survivorGuid) == survivor);
}

TEST_CASE("SceneSerializer: malformed parent indices are rejected") {
    Scene scene("Keep");
    Entity survivor = scene.CreateEntity("Survivor");
    const uint64_t survivorGuid = survivor.GetGuid();
    std::string error;

    CHECK(!SceneSerializer::FromJson(scene,
        R"({"format":"ogen-scene","version":2,"entities":[{"name":"A","parent":-2}]})", &error));
    CHECK(!SceneSerializer::FromJson(scene,
        R"({"format":"ogen-scene","version":2,"entities":[{"name":"A","parent":0.5}]})", &error));
    CHECK(!SceneSerializer::FromJson(scene,
        R"({"format":"ogen-scene","version":2,"entities":[{"name":"A","parent":"0"}]})", &error));
    CHECK(scene.EntityCount() == 1 && scene.FindByGuid(survivorGuid) == survivor);
}

TEST_CASE("SceneSerializer: entity trees, component JSON and validation") {
    Scene s("Trees");
    FullScene(s);
    Entity base = s.FindByName("Base");
    const uint64_t baseGuid = base.GetGuid(), armGuid = s.FindByName("Arm").GetGuid();
    const std::string tree = SceneSerializer::EntityToJson(base, true);
    const size_t before = s.EntityCount();
    // duplicate: new ids, same structure
    Entity copy = SceneSerializer::EntityFromJson(s, tree, Entity(), false);
    CHECK(copy && copy.GetGuid() != baseGuid && copy.GetChildren().size() == 1 && s.EntityCount() == before + 2);
    CHECK(copy.GetChildren().size() == 1 && copy.GetChildren()[0].Get<Joint>().type == Physics::JointType::Hinge);
    // delete + restore with the same ids
    s.DestroyImmediate(base);
    CHECK(!s.FindByGuid(baseGuid) && !s.FindByGuid(armGuid));
    Entity restored = SceneSerializer::EntityFromJson(s, tree, Entity(), true);
    CHECK(restored && restored.GetGuid() == baseGuid && s.FindByGuid(armGuid) && s.FindByGuid(armGuid).GetParent() == restored);
    // component JSON: a patch keeps the other fields; bad values are rejected without change
    Entity arm = s.FindByGuid(armGuid);
    CHECK(SceneSerializer::SetComponentJson(arm, "rigidbody", R"({"mass": 9.5})"));
    CHECK(std::fabs(arm.Get<Rigidbody>().mass - 9.5f) < 1e-6f && arm.Get<Rigidbody>().useGravity);
    std::string error;
    CHECK(!SceneSerializer::SetComponentJson(arm, "rigidbody", R"({"mass": "heavy"})", &error) && std::fabs(arm.Get<Rigidbody>().mass - 9.5f) < 1e-6f);
    CHECK(!SceneSerializer::SetComponentJson(arm, "warpDrive", R"({})", &error) && error.find("unknown") != std::string::npos);
    CHECK(SceneSerializer::SetComponentJson(arm, "light", R"({"type":"Spot","intensity":3})") && arm.Get<Light>().type == LightType::Spot);
    CHECK(SceneSerializer::RemoveComponent(arm, "light") && !arm.Has<Light>());
    // ApplyEntityJson: exact state (components absent from the JSON are removed)
    const std::string state = SceneSerializer::EntityToJson(arm, false);
    arm.Add<Decal>();
    arm.Get<Transform>().position = glm::vec3(9, 9, 9);
    CHECK(SceneSerializer::ApplyEntityJson(arm, state) && !arm.Has<Decal>() && arm.Get<Transform>().position == glm::vec3(1, 2, 3));
    CHECK(!SceneSerializer::ApplyEntityJson(arm, "{not json", &error) && arm.Has<Joint>());
    CHECK(SceneSerializer::ComponentKeys().size() == 24);   // 23 + cadModel (1.1 CAD)
}

TEST_CASE("SceneSerializer: RestoreSnapshot keeps handles, removes new entities, re-creates deleted ones") {
    Scene s("Play");
    FullScene(s);
    const std::string snapshot = SceneSerializer::ToJson(s, false);
    Entity arm = s.FindByName("Arm"), fx = s.FindByName("Fx");
    const uint64_t fxGuid = fx.GetGuid();
    const size_t count = s.EntityCount();
    // "play": move, re-parent, add components, create and destroy entities
    arm.Get<Transform>().position = glm::vec3(-5, 0, 0);
    arm.ClearParent(false);
    arm.Add<Light>();
    s.CreateEntity("Spawned").Add<MeshRenderer>();
    s.DestroyImmediate(fx);
    std::string error;
    CHECK(SceneSerializer::RestoreSnapshot(s, snapshot, &error));
    CHECK(arm.Valid() && arm.Get<Transform>().position == glm::vec3(1, 2, 3) && !arm.Has<Light>());   // same handle
    CHECK(arm.GetParent() == s.FindByName("Base"));
    CHECK(!s.FindByName("Spawned"));
    CHECK(s.FindByGuid(fxGuid) && std::fabs(s.FindByGuid(fxGuid).Get<Trail>().lifetime - 2.5f) < 1e-6f);
    CHECK(s.EntityCount() == count);
}

TEST_CASE("Scene: guids are unique, non-zero and settable") {
    Scene s("Ids");
    Entity a = s.CreateEntity("A"), b = s.CreateEntity("B");
    CHECK(a.GetGuid() != 0 && b.GetGuid() != 0 && a.GetGuid() != b.GetGuid());
    CHECK(s.FindByGuid(a.GetGuid()) == a && !s.FindByGuid(0));
    CHECK(!s.SetGuid(b, a.GetGuid()));   // taken
    CHECK(s.SetGuid(b, 0x1234) && b.GetGuid() == 0x1234 && s.FindByGuid(0x1234) == b);
}
