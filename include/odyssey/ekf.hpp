#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "odyssey/mcl.hpp"
#include "odyssey/pose.hpp"

namespace odyssey::ekf {

/**
 * Units. Configuration angles (sigmas, the incidence limit) are in degrees,
 * like the rest of the user-facing API. The filter state, its covariance and
 * the Pose given to linearizeRange are in inches and math-frame radians
 * (0 = +x, counterclockwise positive), the same as getPose(true). The filter
 * converts its configuration once, when it is constructed.
 */

/** Covariance of the (x, y, theta) state, in inches and math radians. */
using Covariance = std::array<std::array<double, 3>, 3>;

/**
 * Extended Kalman filter parameters. Distances are inches, angles degrees,
 * and every sigma is one standard deviation.
 */
struct Config {
    float initialSigmaX = 1.0f;
    float initialSigmaY = 1.0f;
    float initialSigmaThetaDegrees = 2.0f;
    /**
     * Odometry error per update, scaled by how far the robot moved. Tighter
     * than the particle filter's defaults, which are widened to keep
     * particles diverse
     */
    mcl::MotionNoise motionNoise{0.02f, 0.000873f, 0.01f, 0.0286f};
    /** position uncertainty added per sqrt(second), even when stopped (bumps) */
    float positionRandomWalk = 0.2f;
    /** heading uncertainty added per sqrt(second), degrees (IMU drift) */
    float headingRandomWalkDegrees = 0.115f;
    /** range noise floor. V5 Distance Sensor: about +/-15 mm below 200 mm */
    float rangeSigmaMinimum = 0.6f;
    /** range noise as a fraction of the range. V5: about 5% above 200 mm */
    float rangeSigmaFraction = 0.05f;
    /**
     * Sensor latency, seconds. While the range is changing, a reading
     * describes where the wall was this long ago, so its noise grows by
     * (range rate * rangeLatency)
     */
    float rangeLatency = 0.05f;
    /**
     * Reject a reading whose normalized innovation squared, residual^2 / S,
     * exceeds this. 6.63 is the 99% chi-square bound for one degree of freedom
     */
    float innovationGate = 6.63f;
    /** reject a reading this far from the expected range, whatever the uncertainty */
    float maximumResidual = 12.0f;
    /** reject rays that meet the wall more than this far from perpendicular, degrees */
    float maximumIncidenceAngleDegrees = 45.0f;
    /**
     * reject rays landing within this distance of a corner, where a small
     * pose error changes which wall the ray hits. Collinear segments that
     * meet end to end are one wall, so splitting a wall into pieces adds no
     * corners. A feature narrower than 2 * cornerMargin (a post, a short
     * ledge) can never be fused, which is intended: a small pose error moves
     * the ray off it entirely
     */
    float cornerMargin = 3.0f;
    /**
     * Updates in a row with a pair of facing sensors (on opposite walls)
     * gated with one reading longer and one shorter than expected, both
     * implying the same shift of the robot, before the filter re-acquires.
     * The two must agree within 2 sigma of their combined range noise, and
     * the shift must stay steady over the whole window: if a pair moves it
     * by more than noise explains along a direction the window has already
     * measured (a partner robot driving about), counting starts again. A
     * direction only counts once pairs along it on two different updates
     * agree, so a robot crossing a beam for one update never gets into the
     * jump (with recoverySteps = 1 there is no second update to wait for).
     * The filter then moves the estimate by the least-squares shift over the
     * window's agreed pairs, even when the last update only counted a long
     * reading, and widens its uncertainty by the initial sigmas. Obstacles only ever shorten readings, so a facing long
     * and short pair that agree on the shift mean the estimate itself is off,
     * e.g. after a collision. This relies on the map holding only surfaces
     * the sensors see at their mounting height: a low element they can see
     * over makes readings longer than the map predicts. The jump is not
     * limited by maximumResidual, and heading is never moved. In CORRECTION
     * mode the driving pose only follows a recovery up to
     * CorrectionConfig::maximumTranslationCorrection (the localization service
     * rejects a correction further than that from the current output); SHADOW
     * mode always shows the recovered estimate.
     *
     * A long reading gated within maximumResidual while nothing at all fused
     * also counts, but only widens the uncertainty. Without a pair of facing
     * sensors in range, a shift beyond maximumResidual cannot be recovered
     * automatically: call setPose or resetLocalization. 0 disables recovery
     */
    std::size_t recoverySteps = 5;
    /**
     * Let distance sensors correct heading. Off by default: the IMU heading is
     * usually better than walls can resolve, and a sensor mounted a degree
     * off would otherwise bias it
     */
    bool correctHeading = false;
};

/** A distance sensor's expected range, linearized at a pose. */
struct RangeModel {
    /** the wall the ray hits; range is infinity on a miss */
    mcl::RayHit hit;
    /** d(range) / d(x, y, theta) */
    std::array<double, 3> jacobian{};
    /** cosine of the angle between the ray and the wall's normal, 0 to 1 */
    float cosIncidence = 0;
    /**
     * distance from the hit point to the nearer end of the straight wall,
     * inches. Collinear segments that meet end to end count as one wall, so
     * only a real corner (or a segment at an angle touching the wall) is an
     * end
     */
    float distanceToSegmentEnd = 0;
};

/**
 * Linearize one sensor's expected range against the map at a pose (math
 * radians). The Jacobian's theta entry is per radian.
 */
RangeModel linearizeRange(const Pose &pose, const mcl::SensorModel &sensor,
                          const mcl::FieldModel &field);

struct StepStatus {
    mcl::Estimate estimate;
    /** readings fused into the estimate this step */
    std::size_t fusedCount = 0;
    std::size_t raycastCount = 0;
    /** mean of 1 - |residual| / maximumResidual over fused readings, 0 to 1 */
    float measurementQuality = 0;
    /** uncertainty was widened, and the estimate possibly shifted, to re-acquire (see recoverySteps) */
    bool reacquiring = false;
    /** false if the state went non-finite and the filter recovered */
    bool finite = true;
};

/**
 * Production extended Kalman filter core with no dependency on PROS or
 * hardware. The state is the field pose (x, y, theta) in inches and
 * math-frame radians. Odometry deltas drive the prediction; each distance
 * reading is a scalar measurement of the range to the nearest wall.
 */
class Filter {
    public:
    friend RangeModel linearizeRange(const Pose &pose, const mcl::SensorModel &sensor,
                                     const mcl::FieldModel &field);

    Filter(Config config, mcl::FieldModel field, std::vector<mcl::SensorModel> sensors);

    /** Reset to a known pose with the configured initial uncertainty. */
    void initialize(const Pose &mean);

    /**
     * Predict with an odometry delta, then fuse each reading in turn.
     *
     * @param dtSeconds time since the previous step, for random-walk noise
     *        and range-rate (latency) noise
     */
    StepStatus step(const mcl::OdometryDelta &delta, const std::vector<mcl::Observation> &observations,
                    float dtSeconds);

    const Pose &pose() const;
    const Covariance &covariance() const;
    mcl::Estimate estimate() const;
    const std::vector<mcl::ObservationResult> &observationResults() const;
    /** The configuration as given, in degrees. */
    const Config &config() const;

    private:
    Config config_;
    /** config_'s angles converted to the radians the math uses */
    double initialSigmaThetaRadians_ = 0;
    double headingRandomWalkRadians_ = 0;
    double maximumIncidenceAngleRadians_ = 0;
    double translationFromRotationPerRadian_ = 0;
    double rotationFromTranslationRadians_ = 0;
    mcl::FieldModel field_;
    std::vector<mcl::SensorModel> sensors_;
    /**
     * The straight wall each map segment belongs to. The map never changes,
     * so this is worked out once instead of for every ray
     */
    struct WallRun {
        /** how far the wall extends beyond the segment's x1, y1 and beyond x2, y2, inches */
        double before = 0;
        double after = 0;
        /** where other segments end on the wall, inches along the segment from x1, y1 (may be negative) */
        std::vector<double> junctions;
    };
    std::vector<WallRun> wallRuns_;
    Pose state_;
    Covariance covariance_{};
    /** field-frame velocity over the last prediction: in/s, in/s, rad/s */
    std::array<double, 3> velocity_{};
    std::vector<mcl::ObservationResult> results_;
    /** a gated reading, linearized at the state it will be compared with */
    struct GatedReading {
        double residual;
        /** d(range) / d(x, y); its magnitude is 1 / cos(incidence) */
        double gradientX;
        double gradientY;
        /** the reading's own noise, in inches of range */
        double sigma;
    };
    /**
     * A long and a short gated reading on facing walls: a shift d of the
     * estimate that explains both satisfies direction . d = distance
     */
    struct FacingPair {
        double directionX;
        double directionY;
        double distance;
        /** how far another step's distance along this direction may differ by noise alone */
        double tolerance;
        /** what this step made of the pair, worked out in step() */
        enum class Verdict : std::uint8_t {
            /** nothing to compare it with yet (or, in pending_, not compared this step) */
            NEW,
            /** agrees with the window */
            STEADY,
            /** agrees with a pending pair from an earlier step (or, in pending_, was agreed with) */
            CONFIRMS,
            /** disagrees with a pending pair (or, in pending_, was disagreed with) */
            CONTRADICTS
        };
        Verdict verdict = Verdict::NEW;
    };
    /** facing-pair equations summed as least-squares normal equations */
    struct ShiftEquations {
        double xx = 0;
        double xy = 0;
        double yy = 0;
        double bx = 0;
        double by = 0;
        void add(const FacingPair &pair);
        /**
         * The least-squares shift. When every pair points along one direction
         * the shift is only known along it: the minimum-norm solution
         */
        bool solve(double &shiftX, double &shiftY) const;
        /** whether the pairs so far pin down the shift along a unit direction */
        bool determines(double directionX, double directionY) const;
    };
    /** readings rejected by a residual gate this step, to look for a pose shift */
    std::vector<mcl::Observation> gated_;
    /** gated_ re-linearized at the final state, and the facing pairs among them; kept to reuse their storage */
    std::vector<GatedReading> gatedReadings_;
    std::vector<FacingPair> pairs_;
    /** consecutive steps with evidence the estimate is off (see recoverySteps) */
    std::size_t longGatedSteps_ = 0;
    /**
     * The window's confirmed pairs: each along a direction where pairs from
     * two different steps agreed. Only these move the estimate
     */
    ShiftEquations window_;
    /** pairs along directions the window hasn't measured yet, waiting for a later step to agree */
    std::vector<FacingPair> pending_;

    /** how a reading compares with the map at the current state */
    struct Screening {
        RangeModel model;
        double residual = 0;
        double rangeSigma = 0;
        /** S = H P H^T + R, set once the reading passes the residual limit */
        double innovationVariance = 0;
        double measurementVariance = 0;
        /** NONE if every gate passes */
        mcl::ObservationRejection rejection = mcl::ObservationRejection::NONE;
    };

    /** the wall run of one segment; the only place the walking logic lives */
    static WallRun wallRun(const mcl::FieldModel &field, std::size_t index);
    /** distance from a hit (fraction along its segment) to the nearer end of the straight wall, inches */
    static double distanceToEnd(const WallRun &run, const mcl::Segment &segment, double fraction);
    void resetCovariance();
    void predict(const mcl::OdometryDelta &delta, float dtSeconds);
    /** Fill `pairs` with every long and short gated reading on facing walls that agree on a shift. */
    static void findFacingPairs(const std::vector<GatedReading> &gated, std::vector<FacingPair> &pairs);
    /**
     * Judge this step's pairs against the window and pending_, then move what
     * agreed into the window and keep the rest pending. False if the window
     * had to restart, or if nothing this step is evidence of a shift
     */
    bool weighFacingPairs();
    /** forget the window and the pending pairs */
    void clearWindow();
    /** Run every gate on a reading at the current state and covariance. */
    Screening screen(const mcl::Observation &observation) const;
    /**
     * Re-linearize the readings gated this step at the current state into
     * gatedReadings_, keeping those that still meet a wall they can be
     * compared with, so a shift is measured against the state it will be
     * added to rather than the intermediate states they were gated at.
     */
    void relinearizeGated(StepStatus &status);
    bool fuse(const mcl::Observation &observation, mcl::ObservationResult &result,
              StepStatus &status);
};

} // namespace odyssey::ekf
