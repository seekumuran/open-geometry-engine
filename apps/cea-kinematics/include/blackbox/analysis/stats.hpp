#pragma once

// Statistics used by the Intelligence features. Plain, dependency-free, deterministic: the same input always gives the same bytes.
// Every function ignores non-finite samples (NaN / inf are "invalid readings") and reports how many it ignored; none throws.

#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
#include <vector>

namespace blackbox::analysis {

inline constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

struct Summary {
    std::size_t count{0};    ///< finite samples used
    std::size_t invalid{0};  ///< non-finite samples ignored
    double mean{kNaN}, variance{kNaN}, stddev{kNaN};  ///< sample variance (n-1); NaN below 2 samples
    double min{kNaN}, max{kNaN};
    double median{kNaN}, p05{kNaN}, p25{kNaN}, p75{kNaN}, p95{kNaN}, p99{kNaN};
};
[[nodiscard]] Summary summarize(std::span<const double> values);

/// Linear-interpolated percentile (q in [0,1]) of an ascending-sorted, finite vector; NaN when empty.
[[nodiscard]] double percentile_sorted(std::span<const double> sorted, double q) noexcept;
[[nodiscard]] double median_of(std::vector<double> values);  ///< finite values only; NaN when none
/// Median absolute deviation about `median` (unscaled); NaN when no finite values.
[[nodiscard]] double mad_of(std::vector<double> values, double median);

/// Sample covariance / Pearson correlation over index-aligned pairs; pairs with a non-finite member are skipped.
/// nullopt below 2 usable pairs, or (correlation) when either series is constant.
[[nodiscard]] std::optional<double> covariance(std::span<const double> x, std::span<const double> y);
[[nodiscard]] std::optional<double> correlation(std::span<const double> x, std::span<const double> y);

/// Trailing moving average over `window` samples (window >= 1). One output per input; non-finite inputs are skipped inside the
/// window (the output is NaN while the window holds no finite value).
[[nodiscard]] std::vector<double> moving_average(std::span<const double> values, std::size_t window);

/// Least-squares line v = intercept + slope * t over (possibly irregularly spaced) samples; pairs with a non-finite member are
/// skipped. `r2` in [0,1]. nullopt below 3 usable pairs or when all t are equal.
struct LinearFit {
    std::size_t n{0};
    double slope{0}, intercept{0}, r2{0}, slope_stderr{kNaN};
};
[[nodiscard]] std::optional<LinearFit> linear_fit(std::span<const double> t, std::span<const double> v);

/// Sampling behaviour of one stream from its timestamps in ns. Timestamps <= 0 are "missing" and ignored; a timestamp earlier
/// than its predecessor is counted as out of order and skipped (the series stays monotonic).
struct RateStats {
    std::size_t samples{0};  ///< usable timestamps
    std::size_t missing{0};  ///< timestamps <= 0
    std::size_t out_of_order{0};
    double duration_s{0};
    double mean_hz{0};  ///< (samples-1) / duration
    double median_dt_ms{kNaN}, p95_dt_ms{kNaN}, max_dt_ms{kNaN}, jitter_ms{kNaN};  ///< jitter = stddev of dt
    std::size_t gaps{0};     ///< intervals longer than gap_factor * median dt
    double gap_total_s{0};   ///< time spent in those intervals beyond one median period
};
[[nodiscard]] RateStats rate_stats(std::span<const std::int64_t> times_ns, double gap_factor = 3.0);

/// Pairs each sample of `a` with the nearest-in-time sample of `b` (both ascending, seconds); pairs further apart than `tol_s`
/// are dropped. Used to correlate channels that are not sampled at the same instants.
struct AlignedPairs {
    std::vector<double> a, b;
};
[[nodiscard]] AlignedPairs align_nearest(std::span<const double> ta, std::span<const double> va, std::span<const double> tb, std::span<const double> vb,
                                         double tol_s);

}  // namespace blackbox::analysis
