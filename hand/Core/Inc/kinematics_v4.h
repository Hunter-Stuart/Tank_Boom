/**
 * @file    kinematics_v4.h
 * @brief   Ultra-Defensive Numerical IK Engine V4 — armurdf2 6-Axis Arm
 * @target  STM32H743 (Cortex-M7, 480 MHz, FPv5-SP, DTCM + AXI-SRAM)
 *
 * Production-ready, failsafe inverse kinematics library with:
 *   - Multi-tiered solver fallback (LU → Inflated LU → Jacobian Transpose)
 *   - Manipulability-based sigmoid damping
 *   - Direction-preserving step scaling (no naive clamping)
 *   - Quaternion orientation error via guarded log map
 *   - Bitwise IEEE-754 NaN/Inf firewall on every output
 *   - Zero malloc, zero recursion, deterministic WCET
 *
 * @warning NOT reentrant. DTCM scratchpad is static. Call from one context only.
 */

#ifndef KINEMATICS_V4_H
#define KINEMATICS_V4_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

/* ============================================================================
 * Platform Abstraction: STM32H743 Memory Mapping & Cache Alignment
 * ============================================================================
 * DTCM-RAM : 128 KB @ 0x20000000 — Zero wait state, core-coupled, not cached
 * AXI-SRAM : 512 KB @ 0x24000000 — Cached via L1 D-Cache
 * D-Cache line: 32 bytes on Cortex-M7
 * ========================================================================== */
#ifdef __GNUC__
  #define IK_ALIGNED(n)   __attribute__((aligned(n)))
  #define IK_SECTION(s)   __attribute__((section(s)))
  #define IK_UNUSED        __attribute__((unused))
#else
  #define IK_ALIGNED(n)
  #define IK_SECTION(s)
  #define IK_UNUSED
#endif

/* ============================================================================
 * Compile-Time Constants
 * ============================================================================ */
#define IK_NUM_JOINTS           6       /**< Degrees of freedom                 */
#define IK_MAX_ITERATIONS       10      /**< WCET-bounded iteration cap         */
#define IK_CONVERGENCE_EPS      1e-4f   /**< Early-exit residual threshold      */
#define IK_CONVERGENCE_EPS_SQ   (IK_CONVERGENCE_EPS * IK_CONVERGENCE_EPS)

/* ============================================================================
 * Geometric Data Types — 32-byte aligned for D-Cache line
 * ============================================================================ */

/** @brief 3D position / vector, padded to 32-byte cache line */
typedef struct IK_ALIGNED(32) {
    float x, y, z;
} Vector3f_t;

/** @brief Unit quaternion (Hamilton convention: w + xi + yj + zk) */
typedef struct IK_ALIGNED(32) {
    float w, x, y, z;
} Quatf_t;

/** @brief Cartesian pose: 3D position + quaternion orientation */
typedef struct {
    Vector3f_t pos;
    Quatf_t    ori;
} CartesianPose_t;

/* ============================================================================
 * Configuration Structure
 * ============================================================================ */

/**
 * @brief Complete IK configuration: joint limits, damping gains, and TCP offset.
 *
 * Hard limits   — absolute physical stops from URDF <limit> tags.
 * Soft limits   — step-scaling trigger boundaries from URDF <safety_controller>.
 * TCP           — runtime-configurable Tool Center Point offset from link6 origin.
 */
typedef struct {
    /* ---- Joint Limits (radians) ---- */
    float lower_limits[IK_NUM_JOINTS];       /**< Hard lower limits (URDF <limit>)          */
    float upper_limits[IK_NUM_JOINTS];       /**< Hard upper limits (URDF <limit>)           */
    float soft_lower_limits[IK_NUM_JOINTS];  /**< Soft lower limits (step scaling boundary)  */
    float soft_upper_limits[IK_NUM_JOINTS];  /**< Soft upper limits (step scaling boundary)  */

    /* ---- Damping & Solver Gains ---- */
    float lambda_min;                /**< Min damping λ — far from singularity          */
    float lambda_max;                /**< Max damping λ — near singularity              */
    float manipulability_threshold;  /**< σ_thresh — sigmoid transition center          */
    float sigmoid_sharpness;         /**< k — sigmoid steepness (higher = sharper)      */
    float failsafe_alpha;            /**< Max step-size cap for J^T fallback            */

    /* ---- Tool Center Point (TCP) ---- */
    Vector3f_t tcp_translation;      /**< Translation offset from link6 origin [m]      */
    Quatf_t    tcp_rotation;         /**< Orientation offset from link6 (unit quat)     */
} IK_LimitsConfig_t;

/* ============================================================================
 * Solver Status Codes
 * ============================================================================ */

/**
 * @brief Reports the operational tier the solver used to compute the output.
 *
 * Values are ordered by severity (0 = best, 3 = limit-bound, -1 = fatal).
 * The returned status reflects the *worst* tier invoked across all iterations.
 */
typedef enum {
    IK_SOLVED_PERFECT              =  0,  /**< Converged with error < ε              */
    IK_SOLVED_DAMPED_LU            =  1,  /**< Solved via Damped Least-Squares (LU)  */
    IK_FALLBACK_JACOBIAN_TRANSPOSE =  2,  /**< Tier-3: Jacobian Transpose fallback   */
    IK_ERROR_JOINT_LIMIT_BOUND     =  3,  /**< Step scaled by joint-limit protection */
    IK_FATAL_NUMERICAL_REJECTED    = -1   /**< NaN/Inf detected → output = q_prev    */
} IK_Status_t;

/* ============================================================================
 * Public API
 * ============================================================================ */

/**
 * @brief Initialize IK_LimitsConfig_t with armurdf2 URDF-derived defaults.
 *
 * Sets hard/soft limits from the URDF, conservative damping gains, and
 * identity TCP (no tool offset). Call once at system init, then override
 * individual fields as needed before first IK call.
 *
 * @param[out] config  Configuration struct to populate
 */
void ik_config_init_defaults(IK_LimitsConfig_t* config);

/**
 * @brief Compute forward kinematics for the armurdf2 6-axis arm.
 *
 * Uses Product-of-Exponentials (Rodrigues rotation) with the raw URDF
 * joint origins and axes. Applies the TCP offset from config.
 *
 * @param[in]  q         Joint angles [IK_NUM_JOINTS], radians
 * @param[in]  config    Configuration (TCP offset applied)
 * @param[out] pose_out  Resulting Cartesian pose of the tool tip
 */
void ik_fk_compute(const float* q,
                   const IK_LimitsConfig_t* config,
                   CartesianPose_t* pose_out);

/**
 * @brief Failsafe Industrial Numerical IK Engine — V4 Ultra-Defensive
 *
 * Iterative damped-least-squares solver with 3-tier fallback hierarchy,
 * sigmoid-adaptive damping, direction-preserving step scaling, and
 * NaN/Inf output firewall. Guaranteed to produce a valid output or
 * return q_prev unchanged with IK_FATAL_NUMERICAL_REJECTED status.
 *
 * @param[in]  target   Desired end-effector Cartesian pose
 * @param[in]  q_prev   Current joint angles (encoder / previous cycle) [6], rad
 * @param[in]  config   Read-only system configuration and limits
 * @param[out] q_out    Computed joint angles [6], rad (safe to alias q_prev)
 * @return     IK_Status_t  Worst operational tier used across all iterations
 *
 * @note  Deterministic WCET: bounded by IK_MAX_ITERATIONS with early-exit.
 * @note  Safe aliasing: q_out may point to the same buffer as q_prev.
 */
IK_Status_t ik_engine_v4_execute(const CartesianPose_t* target,
                                 const float* q_prev,
                                 const IK_LimitsConfig_t* config,
                                 float* q_out);

#ifdef __cplusplus
}
#endif

#endif /* KINEMATICS_V4_H */
