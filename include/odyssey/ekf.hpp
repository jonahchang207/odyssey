#pragma once

#include <array>
#include <cstddef>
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
     * each direction is judged on its own: pairs along it must agree with
     * each other within what noise explains on every one of those updates,
     * including the last, or its count starts again (a partner robot driving
     * about, or crossing a beam for fewer updates). An update with no pair at
     * all and nothing fused neither breaks the count nor ends it, and a pair
     * on the other axis coming or going doesn't disturb it. The filter then
     * moves the estimate by the least-squares shift over every direction that
     * made the count and widens its uncertainty by the initial sigmas.
     * Obstacles only ever
     * shorten readings, so a facing long and short pair that agree on the
     * shift mean the estimate itself is off,
     * e.g. after a collision. That needs the map to hold only surfaces the
     * sensors see at their mounting height: a low element they can see over
     * makes readings longer than the map predicts. The filter learns such a
     * reading when it holds for recoverySteps updates while the facing wall
     * confirms the estimate, at least gate-sized; then it is gated rather
     * than fused, and a long one never makes a pair, until the sensor reads
     * nearer the map for recoverySteps updates. A long reading that appears
     * while the facing sensor is already blocked can't be told from a
     * collision and still counts. The jump is not
     * limited by maximumResidual, and heading is never moved. In CORRECTION
     * mode the driving pose only follows a recovery up to
     * CorrectionConfig::maximumTranslationCorrection (the localization service
     * rejects a correction further than that from the current output); SHADOW
     * mode always shows the recovered estimate.
     *
     * A long reading gated within maximumResidual while nothing at all fused
     * also counts, but only widens the uncertainty, and so does a window that
     * runs recoverySteps updates with no direction ready (pairs that keep
     * contradicting each other); a direction still counting carries on.
     * Without a pair of facing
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
    /** x and y the fusions have moved the estimate by in all, inches (see ShiftEquations) */
    std::array<double, 2> correction_{};
    std::vector<mcl::ObservationResult> results_;
    /** a gated reading, linearized at the state it will be compared with */
    struct GatedReading {
        std::size_t sensor;
        /** measured range, inches */
        double range;
        double residual;
        /** d(range) / d(x, y); its magnitude is 1 / cos(incidence) */
        double gradientX;
        double gradientY;
        /** the reading's own noise, in inches of range */
        double sigma;
        /**
         * what its sensor already read off the map while the estimate was
         * confirmed: never the long reading of a pair
         */
        bool explained = false;
    };
    /**
     * How one sensor has read off the map while a fused reading along the
     * same direction (within 20 degrees, either way round) confirmed the
     * estimate there: something the map lacks, such as a robot in front of it
     * or a low element it sees over. A reading that matches it says nothing
     * about the estimate: it isn't fused, and a long one never makes a facing
     * pair
     */
    struct SensorAnomaly {
        /**
         * the steady residual being measured, and over how many confirmed
         * updates (fused or gated; one without a reading is skipped)
         */
        double candidate = 0;
        std::size_t candidateUpdates = 0;
        /** the residual once it held for recoverySteps confirmed updates, at least gate-sized */
        double residual = 0;
        bool known = false;
        /** updates in a row since a reading last matched it, nearer it than the map */
        std::size_t missed = 0;
        /** whether this update has been weighed yet */
        bool weighed = false;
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
    };
    /**
     * facing-pair equations summed as least-squares normal equations. Each
     * pair's distance is the shift as it stood on its own update; fusions
     * since then have already moved the estimate part of the way, so each
     * equation is kept against the total correction at the time (odometry
     * moves the robot and the estimate alike and leaves the shift alone) and
     * solved against the total now. Nothing already corrected is applied twice
     */
    struct ShiftEquations {
        double xx = 0;
        double xy = 0;
        double yy = 0;
        double bx = 0;
        double by = 0;
        /** a pair measured when the corrections so far totaled (correctionX, correctionY) */
        void add(const FacingPair &pair, double correctionX, double correctionY);
        void add(const ShiftEquations &other);
        /**
         * The least-squares shift left once the corrections total (correctionX,
         * correctionY). When every pair points along one direction the shift
         * is only known along it: the minimum-norm solution
         */
        bool solve(double correctionX, double correctionY, double &shiftX, double &shiftY) const;
    };
    /**
     * The pairs along one direction (within 20 degrees of the first, either
     * way round) on consecutive updates that agreed with each other
     */
    struct DirectionTrack {
        double directionX = 0;
        double directionY = 0;
        ShiftEquations equations;
        /**
         * consecutive updates it spans: each with an agreeing pair along it,
         * or with no pair at all and nothing fused, which says nothing against it
         */
        std::size_t updates = 0;
        /** of those, how many in a row lately had no pair along it */
        std::size_t unseen = 0;
        /** this update's verdict, worked out in weighFacingPairs() */
        bool seen = false;
        bool contradicted = false;
    };
    /** readings rejected by a residual gate this step, to look for a pose shift */
    std::vector<mcl::Observation> gated_;
    /** gated_ re-linearized at the final state, and the facing pairs among them; kept to reuse their storage */
    std::vector<GatedReading> gatedReadings_;
    std::vector<FacingPair> pairs_;
    /** consecutive steps with evidence the estimate is off (see recoverySteps) */
    std::size_t longGatedSteps_ = 0;
    /** the window's directions; only one seen on every update of the window moves the estimate */
    std::vector<DirectionTrack> tracks_;
    /** one per sensor */
    std::vector<SensorAnomaly> anomalies_;
    /** a reading fused this step, as it compared with the map just before */
    struct FusedReading {
        std::size_t sensor;
        double range;
        double residual;
        /** unit d(range) / d(x, y) */
        double directionX;
        double directionY;
    };
    std::vector<FusedReading> fusedReadings_;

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
     * Add this step's pairs to the direction tracks: a pair that agrees with
     * its direction's track extends it, one that disagrees restarts it, and a
     * direction seen for the first time starts one. A track not seen this
     * step ends, unless the step had no pair at all and nothing fused
     * (`idle`, whatever it read), which it spans. False if no pair this step
     * is evidence of a shift
     */
    bool weighFacingPairs(bool idle);
    /** forget the window and its direction tracks */
    void clearWindow();
    /**
     * Learn each sensor's anomaly from this step's gated and fused readings,
     * and mark the gated readings it explains. A sensor that fuses forgets its
     * own, and so does one whose readings stay nearer the map than it, or
     * stop, for recoverySteps updates
     */
    void weighAnomalies();
    /** weighAnomalies() for one reading of a sensor */
    bool weighAnomaly(std::size_t sensor, double residual, double range, double gradientX,
                      double gradientY, bool fused);
    /** Whether a reading is within noise of what its sensor is known to read off the map. */
    bool matchesAnomaly(std::size_t sensor, double residual, double range) const;
    /** how far two readings of one anomaly at this measured range may differ by noise alone */
    double anomalyTolerance(double residual, double range) const;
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
