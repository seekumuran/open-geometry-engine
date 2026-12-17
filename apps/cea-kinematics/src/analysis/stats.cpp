#include "blackbox/analysis/stats.hpp"

#include <algorithm>
#include <cmath>

namespace blackbox::analysis {

namespace {
std::vector<double> finite_only(std::span<const double> v) {
    std::vector<double> out;
    out.reserve(v.size());
    for (const double x : v)
        if (std::isfinite(x)) out.push_back(x);
    return out;
}
}  // namespace

double percentile_sorted(std::span<const double> s, double q) noexcept {
    if (s.empty()) return kNaN;
    if (s.size() == 1) return s[0];
    q = std::clamp(q, 0.0, 1.0);
    const double pos = q * static_cast<double>(s.size() - 1);
    const auto lo = static_cast<std::size_t>(std::floor(pos));
    const std::size_t hi = std::min(lo + 1, s.size() - 1);
    const double frac = pos - static_cast<double>(lo);
    return s[lo] + (s[hi] - s[lo]) * frac;
}

Summary summarize(std::span<const double> values) {
    Summary r;
    std::vector<double> v = finite_only(values);
    r.invalid = values.size() - v.size();
    r.count = v.size();
    if (v.empty()) return r;
    std::sort(v.begin(), v.end());
    r.min = v.front();
    r.max = v.back();
    // Welford: stable for large offsets (epoch-scale values).
    double mean = 0, m2 = 0;
    std::size_t n = 0;
    for (const double x : v) {
        ++n;
        const double d = x - mean;
        mean += d / static_cast<double>(n);
        m2 += d * (x - mean);
    }
    r.mean = mean;
    if (n > 1) {
        r.variance = m2 / static_cast<double>(n - 1);
        r.stddev = std::sqrt(r.variance);
    }
    r.median = percentile_sorted(v, 0.5);
    r.p05 = percentile_sorted(v, 0.05);
    r.p25 = percentile_sorted(v, 0.25);
    r.p75 = percentile_sorted(v, 0.75);
    r.p95 = percentile_sorted(v, 0.95);
    r.p99 = percentile_sorted(v, 0.99);
    return r;
}

double median_of(std::vector<double> values) {
    values.erase(std::remove_if(values.begin(), values.end(), [](double x) { return !std::isfinite(x); }), values.end());
    if (values.empty()) return kNaN;
    const std::size_t mid = values.size() / 2;
    std::nth_element(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(mid), values.end());
    const double hi = values[mid];
    if (values.size() % 2 == 1) return hi;
    const double lo = *std::max_element(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(mid));
    return (lo + hi) / 2.0;
}

double mad_of(std::vector<double> values, double median) {
    for (double& x : values) x = std::isfinite(x) ? std::fabs(x - median) : kNaN;
    return median_of(std::move(values));
}

std::optional<double> covariance(std::span<const double> x, std::span<const double> y) {
    const std::size_t n = std::min(x.size(), y.size());
    double mx = 0, my = 0, c = 0;
    std::size_t k = 0;
    for (std::size_t i = 0; i < n; ++i) {  // single-pass co-moment update (Welford)
        if (!std::isfinite(x[i]) || !std::isfinite(y[i])) continue;
        ++k;
        const double dx = x[i] - mx;
        mx += dx / static_cast<double>(k);
        my += (y[i] - my) / static_cast<double>(k);
        c += dx * (y[i] - my);
    }
    if (k < 2) return std::nullopt;
    return c / static_cast<double>(k - 1);
}

std::optional<double> correlation(std::span<const double> x, std::span<const double> y) {
    const std::size_t n = std::min(x.size(), y.size());
    std::vector<double> a, b;
    for (std::size_t i = 0; i < n; ++i)
        if (std::isfinite(x[i]) && std::isfinite(y[i])) {
            a.push_back(x[i]);
            b.push_back(y[i]);
        }
    const auto c = covariance(a, b);
    if (!c) return std::nullopt;
    const Summary sa = summarize(a), sb = summarize(b);
    if (!(sa.stddev > 0) || !(sb.stddev > 0)) return std::nullopt;
    return std::clamp(*c / (sa.stddev * sb.stddev), -1.0, 1.0);
}

std::vector<double> moving_average(std::span<const double> values, std::size_t window) {
    window = std::max<std::size_t>(window, 1);
    std::vector<double> out(values.size(), kNaN);
    double sum = 0;
    std::size_t cnt = 0;
    for (std::size_t i = 0; i < values.size(); ++i) {
        if (std::isfinite(values[i])) {
            sum += values[i];
            ++cnt;
        }
        if (i >= window) {
            const double old = values[i - window];
            if (std::isfinite(old)) {
                sum -= old;
                --cnt;
            }
        }
        if (cnt > 0) out[i] = sum / static_cast<double>(cnt);
    }
    return out;
}

std::optional<LinearFit> linear_fit(std::span<const double> t, std::span<const double> v) {
    const std::size_t n = std::min(t.size(), v.size());
    std::vector<double> tt, vv;
    for (std::size_t i = 0; i < n; ++i)
        if (std::isfinite(t[i]) && std::isfinite(v[i])) {
            tt.push_back(t[i]);
            vv.push_back(v[i]);
        }
    if (tt.size() < 3) return std::nullopt;
    const double t0 = tt.front();  // centre t: keeps the arithmetic exact for epoch-scale times
    double mt = 0, mv = 0;
    for (std::size_t i = 0; i < tt.size(); ++i) {
        mt += tt[i] - t0;
        mv += vv[i];
    }
    mt /= static_cast<double>(tt.size());
    mv /= static_cast<double>(tt.size());
    double stt = 0, stv = 0, svv = 0;
    for (std::size_t i = 0; i < tt.size(); ++i) {
        const double dt = (tt[i] - t0) - mt, dv = vv[i] - mv;
        stt += dt * dt;
        stv += dt * dv;
        svv += dv * dv;
    }
    if (!(stt > 0)) return std::nullopt;
    LinearFit f;
    f.n = tt.size();
    f.slope = stv / stt;
    f.intercept = mv - f.slope * (mt + t0);
    f.r2 = svv > 0 ? std::clamp((stv * stv) / (stt * svv), 0.0, 1.0) : 0.0;
    const double sse = std::max(0.0, svv - f.slope * stv);
    f.slope_stderr = std::sqrt(sse / static_cast<double>(tt.size() - 2) / stt);
    return f;
}

RateStats rate_stats(std::span<const std::int64_t> times_ns, double gap_factor) {
    RateStats r;
    std::vector<std::int64_t> t;
    t.reserve(times_ns.size());
    for (const std::int64_t x : times_ns) {
        if (x <= 0) {
            ++r.missing;
            continue;
        }
        if (!t.empty() && x < t.back()) {
            ++r.out_of_order;
            continue;
        }
        t.push_back(x);
    }
    r.samples = t.size();
    if (t.size() < 2) return r;
    std::vector<double> dts;
    dts.reserve(t.size() - 1);
    for (std::size_t i = 1; i < t.size(); ++i) dts.push_back(static_cast<double>(t[i] - t[i - 1]) / 1e6);
    r.duration_s = static_cast<double>(t.back() - t.front()) / 1e9;
    r.mean_hz = r.duration_s > 0 ? static_cast<double>(t.size() - 1) / r.duration_s : 0.0;
    const Summary s = summarize(dts);
    r.median_dt_ms = s.median;
    r.p95_dt_ms = s.p95;
    r.max_dt_ms = s.max;
    r.jitter_ms = s.stddev;
    for (const double d : dts)
        if (r.median_dt_ms > 0 && d > gap_factor * r.median_dt_ms) {
            ++r.gaps;
            r.gap_total_s += (d - r.median_dt_ms) / 1e3;
        }
    return r;
}

AlignedPairs align_nearest(std::span<const double> ta, std::span<const double> va, std::span<const double> tb, std::span<const double> vb, double tol_s) {
    AlignedPairs out;
    const std::size_t na = std::min(ta.size(), va.size()), nb = std::min(tb.size(), vb.size());
    std::size_t j = 0;
    for (std::size_t i = 0; i < na; ++i) {
        if (!std::isfinite(ta[i]) || !std::isfinite(va[i])) continue;
        while (j + 1 < nb && std::fabs(tb[j + 1] - ta[i]) <= std::fabs(tb[j] - ta[i])) ++j;
        if (j < nb && std::isfinite(tb[j]) && std::isfinite(vb[j]) && std::fabs(tb[j] - ta[i]) <= tol_s) {
            out.a.push_back(va[i]);
            out.b.push_back(vb[j]);
        }
    }
    return out;
}

}  // namespace blackbox::analysis
