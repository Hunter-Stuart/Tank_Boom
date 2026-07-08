/**
 * @file    kinematics_v4.c
 * @brief   Ultra-Defensive Numerical IK Engine V4 — armurdf2 6-Axis Arm
 * @target  STM32H743 (Cortex-M7, 480 MHz, FPv5-SP-D16, DTCM + AXI-SRAM)
 *
 * Forward kinematics via Product-of-Exponentials (Rodrigues rotation) using
 * raw URDF joint origins and non-orthogonal axes. Numerical IK with:
 *   Tier 1: Damped Least-Squares via 6×6 LU with partial pivoting
 *   Tier 2: Inflated damping retry (λ² × 10)
 *   Tier 3: Jacobian Transpose with optimal step-size scalar
 *
 * Zero malloc. Zero recursion. Deterministic WCET.
 *
 * Compile: arm-none-eabi-gcc -Ofast -mcpu=cortex-m7 -mfpu=fpv5-sp-d16
 *          -mfloat-abi=hard -fno-finite-math-only
 */

/* ============================================================================
 * SECTION 1: INCLUDES & INTERNAL CONSTANTS
 * ============================================================================ */
#include "kinematics_v4.h"
#include <math.h>
#include <string.h>

/** @internal LU pivot singularity threshold (single-precision guard) */
#define IK_PIVOT_THRESHOLD          1e-7f

/** @internal Quaternion norm guard for near-zero vectors */
#define IK_QUAT_NORM_EPS            1e-6f

/** @internal Small-angle threshold for quaternion log-map sinc guard */
#define IK_QUAT_SINC_EPS            1e-6f

/** @internal Tier-2 diagonal inflation multiplier (λ² → λ² × 10) */
#define IK_DAMPING_INFLATE_FACTOR   10.0f

/** @internal Guard for J^T optimal α denominator */
#define IK_ALPHA_DENOM_GUARD        1e-20f

/** @internal Minimum Δq magnitude to consider for step scaling */
#define IK_DQ_EPS                   1e-10f

/** @internal Maximum allowed step magnitude per joint per iteration (rad) */
#define IK_MAX_JOINT_STEP           0.35f

/* ============================================================================
 * SECTION 2: STATIC ROBOT MODEL DATA (ROM-able, from armurdf2.urdf)
 * ============================================================================
 *
 * Joint axes: unit vectors in the local joint frame (rpy = 0 for all origins).
 * Joint origins: translation from parent link to joint frame [meters].
 *
 * Non-spherical wrist: J4, J5, J6 have tilted axes in the XZ-plane at ~38.8°.
 * Axes J4 and J6 are identical: (-0.77897, 0, 0.62706).
 * Axis J5 is the complementary tilt: (0.62706, 0, 0.77897).
 */

/** Joint rotation axes (unit vectors, URDF <axis xyz>) */
const float JOINT_AXES[IK_NUM_JOINTS][3] = {
    {  0.0f,      0.0f,  1.0f     },  /* j1: pure Z rotation (base)          */
    {  0.0f,     -1.0f,  0.0f     },  /* j2: -Y rotation (shoulder)          */
    {  0.0f,      1.0f,  0.0f     },  /* j3: +Y rotation (elbow)             */
    { -0.77897f,  0.0f,  0.62706f },  /* j4: tilted wrist 1 (XZ-plane)       */
    {  0.62706f,  0.0f,  0.77897f },  /* j5: tilted wrist 2 (XZ-plane)       */
    { -0.77897f,  0.0f,  0.62706f }   /* j6: tilted wrist 3 (= j4 axis)      */
};

/** Joint origin translations (meters, URDF <origin xyz>) */
const float JOINT_ORIGINS[IK_NUM_JOINTS][3] = {
    {  0.0f,       0.0f,     0.0685f   },  /* j1: base to link1              */
    {  0.0f,      -0.02155f, 0.045f    },  /* j2: link1 to link2             */
    {  0.177f,     0.0585f,  0.0f      },  /* j3: link2 to link3             */
    {  0.032107f, -0.025f,   0.081348f },  /* j4: link3 to link4             */
    { -0.18274f,   0.0f,     0.17406f  },  /* j5: link4 to link5             */
    { -0.093081f,  0.0f,     0.025505f }   /* j6: link5 to link6             */
};

/** Hard joint limits (radians, URDF <limit lower/upper>) */
static const float DEFAULT_HARD_LOWER[IK_NUM_JOINTS] =
    { -1.6f, -0.2f, -0.5f, -3.2f, -2.3f, -2.0f };
static const float DEFAULT_HARD_UPPER[IK_NUM_JOINTS] =
    {  1.6f,  3.2f,  4.0f,  3.2f,  2.3f,  2.0f };

/** Soft joint limits (radians, URDF <safety_controller soft_lower/upper>) */
static const float DEFAULT_SOFT_LOWER[IK_NUM_JOINTS] =
    { -1.57f, -0.2f, -0.5f, -3.14f, -2.2f, -2.0f };
static const float DEFAULT_SOFT_UPPER[IK_NUM_JOINTS] =
    {  1.57f,  3.2f,  4.0f,  3.14f,  2.2f,  2.0f };

/* ============================================================================
 * SECTION 3: DTCM SCRATCHPAD MEMORY (Zero Wait-State Core-Coupled)
 * ============================================================================
 *
 * All temporary loop matrices are placed in DTCM-RAM for deterministic,
 * zero-wait-state access. 32-byte aligned for D-Cache line boundary when
 * the linker maps .dtcm_ram to 0x20000000.
 *
 * Total scratchpad: ~1.1 KB — well within 128 KB DTCM.
 * NOT reentrant: single-context use only (ISR or one RTOS task).
 */

/** 6×6 Geometric Jacobian matrix [row][col] */
static float s_J[6][6]
    IK_SECTION(".dtcm_ram") IK_ALIGNED(32);

/** 6×6 J^T·J product matrix (symmetric, stored full for LU) */
static float s_JtJ[6][6]
    IK_SECTION(".dtcm_ram") IK_ALIGNED(32);

/** 6×6 LU decomposition working buffer (modified in-place) */
static float s_LU[6][6]
    IK_SECTION(".dtcm_ram") IK_ALIGNED(32);

/** J^T · error vector (6×1) */
static float s_Jt_err[IK_NUM_JOINTS]
    IK_SECTION(".dtcm_ram") IK_ALIGNED(32);

/** 6D task-space error: [pos_x, pos_y, pos_z, ori_x, ori_y, ori_z] */
static float s_err[6]
    IK_SECTION(".dtcm_ram") IK_ALIGNED(32);

/** Joint angle delta Δθ (6×1) */
static float s_dq[IK_NUM_JOINTS]
    IK_SECTION(".dtcm_ram") IK_ALIGNED(32);

/** LU pivot index array */
static int s_pivot[IK_NUM_JOINTS]
    IK_SECTION(".dtcm_ram") IK_ALIGNED(32);

/** World-frame joint axes (z_i in world frame) for Jacobian */
static float s_z_world[IK_NUM_JOINTS][3]
    IK_SECTION(".dtcm_ram") IK_ALIGNED(32);

/** World-frame joint positions (p_i in world frame) for Jacobian */
static float s_p_joint[IK_NUM_JOINTS][3]
    IK_SECTION(".dtcm_ram") IK_ALIGNED(32);

/* ============================================================================
 * SECTION 4: IEEE-754 BITWISE FLOAT VALIDATION
 * ============================================================================
 *
 * Must use bitwise checks — NOT isnan()/isinf() — because -Ofast enables
 * -ffinite-math-only which assumes no NaN/Inf and optimizes away those checks.
 * Bitwise inspection of the IEEE-754 exponent field is immune to this.
 */

/**
 * @brief Validate a single float: returns true if finite (not NaN, not ±Inf).
 *
 * IEEE-754 single-precision: bits [30:23] = exponent.
 * NaN/Inf have all-ones exponent (0x7F800000 masked).
 */
static inline bool ik_float_is_valid(float x) {
    union { float f; uint32_t u; } conv;
    conv.f = x;
    return ((conv.u & 0x7F800000u) != 0x7F800000u);
}

/**
 * @brief Validate an array of floats. Returns false if any is NaN or Inf.
 */
static inline bool ik_validate_array(const float* arr, int n) {
    for (int i = 0; i < n; i++) {
        if (!ik_float_is_valid(arr[i])) return false;
    }
    return true;
}

/**
 * @brief Validate a CartesianPose_t. Returns false if any component is NaN/Inf.
 */
static inline bool ik_validate_pose(const CartesianPose_t* p) {
    return ik_float_is_valid(p->pos.x) && ik_float_is_valid(p->pos.y) &&
           ik_float_is_valid(p->pos.z) && ik_float_is_valid(p->ori.w) &&
           ik_float_is_valid(p->ori.x) && ik_float_is_valid(p->ori.y) &&
           ik_float_is_valid(p->ori.z);
}

/* ============================================================================
 * SECTION 5: QUATERNION OPERATIONS
 * ============================================================================ */

/**
 * @brief Normalize a quaternion in-place with zero-norm guard.
 *        If norm is near zero, returns identity quaternion (1,0,0,0).
 */
static void quat_normalize(Quatf_t* q) {
    float norm_sq = q->w * q->w + q->x * q->x + q->y * q->y + q->z * q->z;
    if (norm_sq < IK_QUAT_NORM_EPS * IK_QUAT_NORM_EPS) {
        q->w = 1.0f; q->x = 0.0f; q->y = 0.0f; q->z = 0.0f;
        return;
    }
    float inv_norm = 1.0f / sqrtf(norm_sq);
    q->w *= inv_norm;
    q->x *= inv_norm;
    q->y *= inv_norm;
    q->z *= inv_norm;
}

/**
 * @brief Convert quaternion to 3×3 rotation matrix (row-major, 9 floats).
 */
static void quat_to_rot(const Quatf_t* q, float R[9]) {
    float ww = q->w * q->w, xx = q->x * q->x;
    float yy = q->y * q->y, zz = q->z * q->z;
    float wx = q->w * q->x, wy = q->w * q->y, wz = q->w * q->z;
    float xy = q->x * q->y, xz = q->x * q->z, yz = q->y * q->z;

    R[0] = ww + xx - yy - zz;  R[1] = 2.0f * (xy - wz);    R[2] = 2.0f * (xz + wy);
    R[3] = 2.0f * (xy + wz);   R[4] = ww - xx + yy - zz;   R[5] = 2.0f * (yz - wx);
    R[6] = 2.0f * (xz - wy);   R[7] = 2.0f * (yz + wx);    R[8] = ww - xx - yy + zz;
}

/**
 * @brief Convert 3×3 rotation matrix to unit quaternion (Shepperd's method).
 *
 * Numerically stable for all rotations by selecting the largest diagonal
 * element to avoid division by near-zero values.
 */
static void rot_to_quat(const float R[9], Quatf_t* q) {
    float trace = R[0] + R[4] + R[8];

    if (trace > 0.0f) {
        float s = 2.0f * sqrtf(1.0f + trace);
        float inv_s = 1.0f / s;
        q->w = 0.25f * s;
        q->x = (R[7] - R[5]) * inv_s;   /* (R21 - R12) / s */
        q->y = (R[2] - R[6]) * inv_s;   /* (R02 - R20) / s */
        q->z = (R[3] - R[1]) * inv_s;   /* (R10 - R01) / s */
    } else if (R[0] > R[4] && R[0] > R[8]) {
        float s = 2.0f * sqrtf(1.0f + R[0] - R[4] - R[8]);
        float inv_s = 1.0f / s;
        q->w = (R[7] - R[5]) * inv_s;
        q->x = 0.25f * s;
        q->y = (R[1] + R[3]) * inv_s;
        q->z = (R[2] + R[6]) * inv_s;
    } else if (R[4] > R[8]) {
        float s = 2.0f * sqrtf(1.0f + R[4] - R[0] - R[8]);
        float inv_s = 1.0f / s;
        q->w = (R[2] - R[6]) * inv_s;
        q->x = (R[1] + R[3]) * inv_s;
        q->y = 0.25f * s;
        q->z = (R[5] + R[7]) * inv_s;
    } else {
        float s = 2.0f * sqrtf(1.0f + R[8] - R[0] - R[4]);
        float inv_s = 1.0f / s;
        q->w = (R[3] - R[1]) * inv_s;
        q->x = (R[2] + R[6]) * inv_s;
        q->y = (R[5] + R[7]) * inv_s;
        q->z = 0.25f * s;
    }

    /* Ensure canonical form: w >= 0 (positive hemisphere) */
    if (q->w < 0.0f) {
        q->w = -q->w; q->x = -q->x; q->y = -q->y; q->z = -q->z;
    }
}

/**
 * @brief Compute orientation error as a 3D angular error vector via
 *        quaternion error → guarded logarithm map.
 *
 * q_err = q_target * conj(q_current)
 * If q_err.w < 0, negate for shortest-path rotation.
 * Log map: ω = 2·atan2(|v|, w)·v/|v| with small-angle guard.
 *
 * @param[in]  q_target  Desired orientation (unit quaternion)
 * @param[in]  q_current Current orientation (unit quaternion)
 * @param[out] omega_err 3D angular error [ωx, ωy, ωz] (radians)
 */
static void quat_error_log_map(const Quatf_t* q_target,
                                const Quatf_t* q_current,
                                float omega_err[3])
{
    /* q_err = q_target * conj(q_current) */
    float tw = q_target->w, tx = q_target->x;
    float ty = q_target->y, tz = q_target->z;
    float cw = q_current->w, cx = q_current->x;
    float cy = q_current->y, cz = q_current->z;

    float ew =  tw * cw + tx * cx + ty * cy + tz * cz;
    float ex = -tw * cx + tx * cw - ty * cz + tz * cy;
    float ey = -tw * cy + tx * cz + ty * cw - tz * cx;
    float ez = -tw * cz - tx * cy + ty * cx + tz * cw;

    /* Hemisphere correction: ensure shortest-path (ew >= 0) */
    if (ew < 0.0f) {
        ew = -ew; ex = -ex; ey = -ey; ez = -ez;
    }

    /* Quaternion logarithm map: q_err → ω ∈ ℝ³ */
    float v_norm_sq = ex * ex + ey * ey + ez * ez;
    float v_norm = sqrtf(v_norm_sq);

    float scale;
    if (v_norm < IK_QUAT_SINC_EPS) {
        /* Small-angle linear approximation: ω ≈ 2·v */
        scale = 2.0f;
    } else {
        /* Full log map: ω = 2·atan2(|v|, w)·v/|v| */
        scale = 2.0f * atan2f(v_norm, ew) / v_norm;
    }

    omega_err[0] = scale * ex;
    omega_err[1] = scale * ey;
    omega_err[2] = scale * ez;
}

/* ============================================================================
 * SECTION 6: FORWARD KINEMATICS (Product-of-Exponentials via Rodrigues)
 * ============================================================================
 *
 * Iterative transform chain: T = Πᵢ [ Trans(origin_i) · Rot(axis_i, q_i) ]
 *
 * Rodrigues rotation formula for unit axis (ax, ay, az), angle θ:
 *   R = I + sin(θ)·K + (1-cos(θ))·K²
 * where K is the skew-symmetric matrix of the axis.
 *
 * Equivalent closed-form per-element:
 *   R[r][c] = cos(θ)·δ_rc + (1-cos(θ))·a_r·a_c + sin(θ)·ε_rcs·a_s
 *
 * Side effect: fills s_z_world[] and s_p_joint[] for Jacobian computation.
 */

/**
 * @brief Compute FK chain, outputting EE rotation matrix and translation.
 *
 * Also populates s_z_world[i] and s_p_joint[i] as side-effects for
 * subsequent Jacobian computation.
 *
 * @param[in]  q      Joint angles [6], radians
 * @param[in]  config Configuration (TCP offset)
 * @param[out] R_ee   EE rotation matrix (3×3 row-major, 9 floats)
 * @param[out] t_ee   EE translation (3 floats, meters)
 */
static void compute_fk_chain(const float* q,
                              const IK_LimitsConfig_t* config,
                              float R_ee[9],
                              float t_ee[3])
{
    /* Cumulative rotation (3×3 row-major) and translation */
    float R[9] = { 1.0f, 0.0f, 0.0f,
                   0.0f, 1.0f, 0.0f,
                   0.0f, 0.0f, 1.0f };
    float t[3] = { 0.0f, 0.0f, 0.0f };

    for (int i = 0; i < IK_NUM_JOINTS; i++) {
        /* --- Step 1: Apply joint origin translation --- */
        /* t_cum += R_cum * origin[i] */
        float ox = JOINT_ORIGINS[i][0];
        float oy = JOINT_ORIGINS[i][1];
        float oz = JOINT_ORIGINS[i][2];

        t[0] += R[0] * ox + R[1] * oy + R[2] * oz;
        t[1] += R[3] * ox + R[4] * oy + R[5] * oz;
        t[2] += R[6] * ox + R[7] * oy + R[8] * oz;

        /* --- Step 2: Record world-frame axis & joint position --- */
        float ax = JOINT_AXES[i][0];
        float ay = JOINT_AXES[i][1];
        float az = JOINT_AXES[i][2];

        s_z_world[i][0] = R[0] * ax + R[1] * ay + R[2] * az;
        s_z_world[i][1] = R[3] * ax + R[4] * ay + R[5] * az;
        s_z_world[i][2] = R[6] * ax + R[7] * ay + R[8] * az;

        s_p_joint[i][0] = t[0];
        s_p_joint[i][1] = t[1];
        s_p_joint[i][2] = t[2];

        /* --- Step 3: Apply joint rotation via Rodrigues formula --- */
        float theta = q[i];
        float ct = cosf(theta);
        float st = sinf(theta);
        float oc = 1.0f - ct;   /* "one minus cosine" */

        /* Joint rotation matrix Rj (Rodrigues) */
        float Rj[9];
        Rj[0] = ct + ax * ax * oc;
        Rj[1] = ax * ay * oc - az * st;
        Rj[2] = ax * az * oc + ay * st;
        Rj[3] = ay * ax * oc + az * st;
        Rj[4] = ct + ay * ay * oc;
        Rj[5] = ay * az * oc - ax * st;
        Rj[6] = az * ax * oc - ay * st;
        Rj[7] = az * ay * oc + ax * st;
        Rj[8] = ct + az * az * oc;

        /* R_new = R_cum * Rj  (3×3 multiply, ~27 FMA) */
        float Rn[9];
        Rn[0] = R[0] * Rj[0] + R[1] * Rj[3] + R[2] * Rj[6];
        Rn[1] = R[0] * Rj[1] + R[1] * Rj[4] + R[2] * Rj[7];
        Rn[2] = R[0] * Rj[2] + R[1] * Rj[5] + R[2] * Rj[8];
        Rn[3] = R[3] * Rj[0] + R[4] * Rj[3] + R[5] * Rj[6];
        Rn[4] = R[3] * Rj[1] + R[4] * Rj[4] + R[5] * Rj[7];
        Rn[5] = R[3] * Rj[2] + R[4] * Rj[5] + R[5] * Rj[8];
        Rn[6] = R[6] * Rj[0] + R[7] * Rj[3] + R[8] * Rj[6];
        Rn[7] = R[6] * Rj[1] + R[7] * Rj[4] + R[8] * Rj[7];
        Rn[8] = R[6] * Rj[2] + R[7] * Rj[5] + R[8] * Rj[8];

        memcpy(R, Rn, sizeof(float) * 9);
    }

    /* --- Step 4: Apply TCP offset --- */
    /* T_ee = T_chain * T_tcp */
    float tcp_R[9];
    Quatf_t tcp_q = config->tcp_rotation;
    quat_normalize(&tcp_q);
    quat_to_rot(&tcp_q, tcp_R);

    /* t_ee = R_chain * tcp_translation + t_chain */
    float tcx = config->tcp_translation.x;
    float tcy = config->tcp_translation.y;
    float tcz = config->tcp_translation.z;

    t_ee[0] = t[0] + R[0] * tcx + R[1] * tcy + R[2] * tcz;
    t_ee[1] = t[1] + R[3] * tcx + R[4] * tcy + R[5] * tcz;
    t_ee[2] = t[2] + R[6] * tcx + R[7] * tcy + R[8] * tcz;

    /* R_ee = R_chain * R_tcp */
    R_ee[0] = R[0] * tcp_R[0] + R[1] * tcp_R[3] + R[2] * tcp_R[6];
    R_ee[1] = R[0] * tcp_R[1] + R[1] * tcp_R[4] + R[2] * tcp_R[7];
    R_ee[2] = R[0] * tcp_R[2] + R[1] * tcp_R[5] + R[2] * tcp_R[8];
    R_ee[3] = R[3] * tcp_R[0] + R[4] * tcp_R[3] + R[5] * tcp_R[6];
    R_ee[4] = R[3] * tcp_R[1] + R[4] * tcp_R[4] + R[5] * tcp_R[7];
    R_ee[5] = R[3] * tcp_R[2] + R[4] * tcp_R[5] + R[5] * tcp_R[8];
    R_ee[6] = R[6] * tcp_R[0] + R[7] * tcp_R[3] + R[8] * tcp_R[6];
    R_ee[7] = R[6] * tcp_R[1] + R[7] * tcp_R[4] + R[8] * tcp_R[7];
    R_ee[8] = R[6] * tcp_R[2] + R[7] * tcp_R[5] + R[8] * tcp_R[8];
}

/* ============================================================================
 * SECTION 7: GEOMETRIC JACOBIAN COMPUTATION
 * ============================================================================
 *
 * For revolute joint i:
 *   J_linear[i]  = z_i × (p_ee − p_i)    (3×1 linear velocity)
 *   J_angular[i] = z_i                    (3×1 angular velocity)
 *
 * Requires s_z_world[] and s_p_joint[] populated by compute_fk_chain().
 * Output: s_J[6][6] — rows 0-2 linear, rows 3-5 angular; columns = joints.
 */
static void compute_jacobian(const float t_ee[3]) {
    for (int i = 0; i < IK_NUM_JOINTS; i++) {
        /* Displacement from joint i to end-effector */
        float dx = t_ee[0] - s_p_joint[i][0];
        float dy = t_ee[1] - s_p_joint[i][1];
        float dz = t_ee[2] - s_p_joint[i][2];

        float zx = s_z_world[i][0];
        float zy = s_z_world[i][1];
        float zz = s_z_world[i][2];

        /* Linear velocity: J_v = z × d */
        s_J[0][i] = zy * dz - zz * dy;
        s_J[1][i] = zz * dx - zx * dz;
        s_J[2][i] = zx * dy - zy * dx;

        /* Angular velocity: J_ω = z */
        s_J[3][i] = zx;
        s_J[4][i] = zy;
        s_J[5][i] = zz;
    }
}

/* ============================================================================
 * SECTION 8: JᵀJ AND Jᵀe MATRIX COMPUTATIONS
 * ============================================================================ */

/**
 * @brief Compute JᵀJ (6×6 symmetric) and Jᵀe (6×1) from the Jacobian.
 *
 * JᵀJ[i][j] = Σ_k J[k][i] · J[k][j]   (k = 0..5)
 * Jᵀe[i]    = Σ_k J[k][i] · err[k]     (k = 0..5)
 *
 * Exploits symmetry: compute upper triangle, mirror to lower.
 */
static void compute_JtJ_and_Jte(void) {
    /* JᵀJ — symmetric, compute upper triangle then mirror */
    for (int i = 0; i < IK_NUM_JOINTS; i++) {
        for (int j = i; j < IK_NUM_JOINTS; j++) {
            float sum = 0.0f;
            for (int k = 0; k < 6; k++) {
                sum += s_J[k][i] * s_J[k][j];
            }
            s_JtJ[i][j] = sum;
            s_JtJ[j][i] = sum;   /* mirror */
        }
    }

    /* Jᵀe */
    for (int i = 0; i < IK_NUM_JOINTS; i++) {
        float sum = 0.0f;
        for (int k = 0; k < 6; k++) {
            sum += s_J[k][i] * s_err[k];
        }
        s_Jt_err[i] = sum;
    }
}

/* ============================================================================
 * SECTION 9: MANIPULABILITY PROXY & SIGMOID DAMPING
 * ============================================================================
 *
 * True manipulability: σ = √det(J·Jᵀ) — expensive (6×6 determinant).
 *
 * Algebraic proxy from JᵀJ diagonals (Hadamard-like bound):
 *   σ_proxy = √(∏ᵢ JᵀJ[i][i])
 *
 * This correlates with σ: when any column of J shrinks (approaching singularity),
 * the corresponding JᵀJ diagonal shrinks, driving σ_proxy toward zero.
 *
 * Sigmoid damping schedule:
 *   λ = λ_min + (λ_max − λ_min) / (1 + exp(k · (σ − σ_thresh)))
 *
 * Far from singularity (σ >> σ_thresh): λ → λ_min (minimal damping)
 * Near singularity (σ → 0):             λ → λ_max (strong damping)
 */
static float compute_sigmoid_lambda(const IK_LimitsConfig_t* config) {
    /* Compute manipulability proxy: product of JᵀJ diagonals */
    float diag_prod = s_JtJ[0][0];
    for (int i = 1; i < IK_NUM_JOINTS; i++) {
        float d = s_JtJ[i][i];
        /* Guard: if any diagonal ≤ 0, arm is at singularity */
        if (d < 1e-12f) d = 1e-12f;
        diag_prod *= d;
    }
    /* Guard first element too */
    if (diag_prod < 1e-30f) diag_prod = 1e-30f;

    float sigma = sqrtf(diag_prod);

    /* Sigmoid activation */
    float k = config->sigmoid_sharpness;
    float sigma_t = config->manipulability_threshold;

    /* Clamp exponent to prevent overflow in expf() */
    float exponent = k * (sigma - sigma_t);
    if (exponent > 20.0f) exponent = 20.0f;
    if (exponent < -20.0f) exponent = -20.0f;

    float sigmoid_val = 1.0f / (1.0f + expf(exponent));

    /* λ = λ_min + (λ_max − λ_min) · sigmoid */
    float lambda = config->lambda_min +
                   (config->lambda_max - config->lambda_min) * sigmoid_val;

    return lambda;
}

/* ============================================================================
 * SECTION 10: 6×6 LU DECOMPOSITION WITH PARTIAL PIVOTING
 * ============================================================================
 *
 * In-place Doolittle decomposition: A → L\U where:
 *   - L: lower triangular with unit diagonal (stored below diagonal)
 *   - U: upper triangular (stored on and above diagonal)
 *   - Pivot array tracks row permutations for P·A = L·U
 *
 * Returns true on success, false if a near-zero pivot is detected
 * (threshold: IK_PIVOT_THRESHOLD).
 */
static bool lu_decompose_6x6(void) {
    /* Initialize pivot permutation to identity */
    for (int i = 0; i < 6; i++) {
        s_pivot[i] = i;
    }

    for (int k = 0; k < 6; k++) {
        /* --- Partial pivoting: find max |A[i][k]| for i ∈ [k, 5] --- */
        float max_val = fabsf(s_LU[k][k]);
        int max_row = k;
        for (int i = k + 1; i < 6; i++) {
            float v = fabsf(s_LU[i][k]);
            if (v > max_val) {
                max_val = v;
                max_row = i;
            }
        }

        /* --- Singularity check --- */
        if (max_val < IK_PIVOT_THRESHOLD) {
            return false;
        }

        /* --- Row swap (both matrix and pivot index) --- */
        if (max_row != k) {
            int tmp_idx = s_pivot[k];
            s_pivot[k] = s_pivot[max_row];
            s_pivot[max_row] = tmp_idx;

            for (int j = 0; j < 6; j++) {
                float tmp_val = s_LU[k][j];
                s_LU[k][j] = s_LU[max_row][j];
                s_LU[max_row][j] = tmp_val;
            }
        }

        /* --- Gaussian elimination --- */
        float inv_pivot = 1.0f / s_LU[k][k];
        for (int i = k + 1; i < 6; i++) {
            s_LU[i][k] *= inv_pivot;
            float lik = s_LU[i][k];
            for (int j = k + 1; j < 6; j++) {
                s_LU[i][j] -= lik * s_LU[k][j];
            }
        }
    }

    return true;
}

/**
 * @brief Forward/backward substitution to solve LU·x = P·b.
 *
 * Uses the LU factorization and pivot array from lu_decompose_6x6().
 *
 * @param[in]  b  Right-hand side vector (6×1)
 * @param[out] x  Solution vector (6×1)
 */
static void lu_solve_6x6(const float b[6], float x[6]) {
    float y[6];

    /* Forward substitution: L·y = P·b */
    for (int i = 0; i < 6; i++) {
        y[i] = b[s_pivot[i]];
        for (int j = 0; j < i; j++) {
            y[i] -= s_LU[i][j] * y[j];
        }
    }

    /* Backward substitution: U·x = y */
    for (int i = 5; i >= 0; i--) {
        x[i] = y[i];
        for (int j = i + 1; j < 6; j++) {
            x[i] -= s_LU[i][j] * x[j];
        }
        x[i] /= s_LU[i][i];
    }
}

/* ============================================================================
 * SECTION 11: DIRECTION-PRESERVING STEP SCALING
 * ============================================================================
 *
 * After computing Δθ, project forward: θ_new = θ_prev + Δθ.
 * If any joint i exceeds its SOFT limit, compute the maximum scaling
 * factor γ ∈ (0, 1] that brings the most-violating joint exactly to
 * its limit. Apply γ uniformly to the entire Δθ vector.
 *
 * This preserves the Cartesian direction of the end-effector step,
 * unlike naive per-joint clamping which distorts the velocity vector.
 *
 * @param[in]     q_prev Current joint angles [6]
 * @param[in,out] dq     Joint step (scaled in-place) [6]
 * @param[in]     config Configuration with soft limits
 * @return true if any scaling was applied (γ < 1)
 */
static bool direction_preserving_step_scale(const float q_prev[6],
                                             float dq[6],
                                             const IK_LimitsConfig_t* config)
{
    float gamma = 1.0f;

    for (int i = 0; i < IK_NUM_JOINTS; i++) {
        float q_new = q_prev[i] + dq[i];

        if (q_new > config->soft_upper_limits[i] && dq[i] > IK_DQ_EPS) {
            float g = (config->soft_upper_limits[i] - q_prev[i]) / dq[i];
            if (g < gamma) gamma = g;
        } else if (q_new < config->soft_lower_limits[i] && dq[i] < -IK_DQ_EPS) {
            float g = (config->soft_lower_limits[i] - q_prev[i]) / dq[i];
            if (g < gamma) gamma = g;
        }
    }

    /* Clamp gamma to [0, 1] — defensive, handles edge cases where
     * q_prev is already at or beyond the soft limit */
    if (gamma < 0.0f) gamma = 0.0f;
    if (gamma > 1.0f) gamma = 1.0f;

    if (gamma < 1.0f) {
        for (int i = 0; i < IK_NUM_JOINTS; i++) {
            dq[i] *= gamma;
        }
        return true;
    }

    return false;
}

/* ============================================================================
 * SECTION 12: PER-JOINT STEP MAGNITUDE LIMITER
 * ============================================================================
 *
 * Additional safety: cap the maximum joint step per iteration to prevent
 * violent motions during transients, while still preserving direction.
 */
static void limit_step_magnitude(float dq[6]) {
    float max_step = 0.0f;
    for (int i = 0; i < IK_NUM_JOINTS; i++) {
        float a = fabsf(dq[i]);
        if (a > max_step) max_step = a;
    }
    if (max_step > IK_MAX_JOINT_STEP) {
        float scale = IK_MAX_JOINT_STEP / max_step;
        for (int i = 0; i < IK_NUM_JOINTS; i++) {
            dq[i] *= scale;
        }
    }
}

/* ============================================================================
 * SECTION 13: MAIN IK ENGINE — V4 ULTRA-DEFENSIVE
 * ============================================================================ */

IK_Status_t ik_engine_v4_execute(const CartesianPose_t* target,
                                  const float* q_prev,
                                  const IK_LimitsConfig_t* config,
                                  float* q_out)
{
    /* ================================================================
     * PHASE 0: INPUT VALIDATION — Bitwise NaN/Inf firewall
     * ================================================================ */
    if (!ik_validate_pose(target) || !ik_validate_array(q_prev, IK_NUM_JOINTS)) {
        /* Reject poisoned inputs: output previous angles unchanged */
        for (int i = 0; i < IK_NUM_JOINTS; i++) {
            q_out[i] = ik_float_is_valid(q_prev[i]) ? q_prev[i] : 0.0f;
        }
        return IK_FATAL_NUMERICAL_REJECTED;
    }

    /* ================================================================
     * PHASE 1: INITIALIZE WORKING COPY
     * ================================================================ */
    float q_work[IK_NUM_JOINTS];
    for (int i = 0; i < IK_NUM_JOINTS; i++) {
        q_work[i] = q_prev[i];
        /* Hard-clamp initial state to physical limits (safety net) */
        if (q_work[i] < config->lower_limits[i])
            q_work[i] = config->lower_limits[i];
        if (q_work[i] > config->upper_limits[i])
            q_work[i] = config->upper_limits[i];
    }

    /* Normalize target quaternion (local copy to avoid const violation) */
    Quatf_t target_ori = target->ori;
    quat_normalize(&target_ori);

    /* Track worst solver tier across all iterations */
    IK_Status_t worst_status = IK_SOLVED_PERFECT;
    bool converged = false;

    /* ================================================================
     * PHASE 2: ITERATIVE SOLVER LOOP (WCET-bounded)
     * ================================================================ */
    for (int iter = 0; iter < IK_MAX_ITERATIONS; iter++) {

        /* ---- Step 2a: Forward Kinematics ---- */
        float R_ee[9], t_ee[3];
        compute_fk_chain(q_work, config, R_ee, t_ee);

        /* ---- Step 2b: Compute 6D task-space error ---- */
        /* Position error: e_pos = target.pos − FK.pos */
        s_err[0] = target->pos.x - t_ee[0];
        s_err[1] = target->pos.y - t_ee[1];
        s_err[2] = target->pos.z - t_ee[2];

        /* Orientation error: e_ori via quaternion log map */
        Quatf_t q_current;
        rot_to_quat(R_ee, &q_current);
        quat_error_log_map(&target_ori, &q_current, &s_err[3]);

        /* ---- Step 2c: Convergence check (squared norm, no sqrt) ---- */
        float err_sq = 0.0f;
        for (int i = 0; i < 6; i++) {
            err_sq += s_err[i] * s_err[i];
        }

        if (err_sq < IK_CONVERGENCE_EPS_SQ) {
            converged = true;
            break;
        }

        /* ---- Step 2d: Geometric Jacobian ---- */
        compute_jacobian(t_ee);

        /* ---- Step 2e: JᵀJ and Jᵀe ---- */
        compute_JtJ_and_Jte();

        /* ---- Step 2f: Sigmoid adaptive damping ---- */
        float lambda = compute_sigmoid_lambda(config);
        float lambda_sq = lambda * lambda;

        /* ---- Step 2g: Prepare DLS system (JᵀJ + λ²I) ---- */
        for (int i = 0; i < 6; i++) {
            for (int j = 0; j < 6; j++) {
                s_LU[i][j] = s_JtJ[i][j];
            }
            s_LU[i][i] += lambda_sq;
        }

        /* ================================================================
         * TIER 1: LU Decomposition with partial pivoting
         * ================================================================ */
        IK_Status_t iter_status = IK_SOLVED_DAMPED_LU;
        bool lu_ok = lu_decompose_6x6();

        if (!lu_ok) {
            /* ============================================================
             * TIER 2: Inflate damping (λ² × 10), retry LU
             * ============================================================ */
            lambda_sq *= IK_DAMPING_INFLATE_FACTOR;
            for (int i = 0; i < 6; i++) {
                for (int j = 0; j < 6; j++) {
                    s_LU[i][j] = s_JtJ[i][j];
                }
                s_LU[i][i] += lambda_sq;
            }
            lu_ok = lu_decompose_6x6();
        }

        if (lu_ok) {
            /* LU succeeded (Tier 1 or 2) → solve for Δθ */
            lu_solve_6x6(s_Jt_err, s_dq);
        } else {
            /* ============================================================
             * TIER 3: JACOBIAN TRANSPOSE FALLBACK
             * ============================================================
             *
             * Δθ = α · Jᵀ · e
             *
             * Optimal α (minimizes linear approximation of residual):
             *   α = eᵀ·(J·Jᵀ·e) / ‖J·Jᵀ·e‖²
             *
             * Since Jᵀe is already computed, J·(Jᵀe) = J·Jᵀ·e.
             */
            iter_status = IK_FALLBACK_JACOBIAN_TRANSPOSE;

            /* Compute JJᵀe = J · Jᵀe */
            float JJte[6];
            for (int i = 0; i < 6; i++) {
                float sum = 0.0f;
                for (int j = 0; j < IK_NUM_JOINTS; j++) {
                    sum += s_J[i][j] * s_Jt_err[j];
                }
                JJte[i] = sum;
            }

            /* Optimal step size: α = dot(e, JJᵀe) / dot(JJᵀe, JJᵀe) */
            float num = 0.0f, den = 0.0f;
            for (int i = 0; i < 6; i++) {
                num += s_err[i] * JJte[i];
                den += JJte[i] * JJte[i];
            }

            float alpha;
            if (den > IK_ALPHA_DENOM_GUARD) {
                alpha = num / den;
            } else {
                alpha = config->failsafe_alpha;
            }
            /* Clamp α to be conservative and non-negative */
            if (alpha > config->failsafe_alpha) alpha = config->failsafe_alpha;
            if (alpha < 0.0f) alpha = 0.0f;

            /* Δθ = α · Jᵀe */
            for (int i = 0; i < IK_NUM_JOINTS; i++) {
                s_dq[i] = alpha * s_Jt_err[i];
            }
        }

        /* Track worst status across iterations */
        if (iter_status > worst_status) {
            worst_status = iter_status;
        }

        /* ---- Step 2h: Per-joint step magnitude limiter ---- */
        limit_step_magnitude(s_dq);

        /* ---- Step 2i: Direction-preserving step scaling ---- */
        bool was_scaled = direction_preserving_step_scale(q_work, s_dq, config);
        if (was_scaled && IK_ERROR_JOINT_LIMIT_BOUND > worst_status) {
            worst_status = IK_ERROR_JOINT_LIMIT_BOUND;
        }

        /* ---- Step 2j: Apply Δθ ---- */
        for (int i = 0; i < IK_NUM_JOINTS; i++) {
            q_work[i] += s_dq[i];
        }

        /* ---- Step 2k: Hard-clamp absolute safety net ---- */
        /* Should rarely activate — step scaling handles soft limits. */
        for (int i = 0; i < IK_NUM_JOINTS; i++) {
            if (q_work[i] < config->lower_limits[i])
                q_work[i] = config->lower_limits[i];
            if (q_work[i] > config->upper_limits[i])
                q_work[i] = config->upper_limits[i];
        }
    }

    /* ================================================================
     * PHASE 3: OUTPUT VALIDATION — Final NaN/Inf firewall
     * ================================================================ */
    if (!ik_validate_array(q_work, IK_NUM_JOINTS)) {
        /* FATAL: numerical corruption leaked through solver.
         * Output previous angles unchanged. */
        for (int i = 0; i < IK_NUM_JOINTS; i++) {
            q_out[i] = q_prev[i];
        }
        return IK_FATAL_NUMERICAL_REJECTED;
    }

    /* ---- Copy validated output ---- */
    for (int i = 0; i < IK_NUM_JOINTS; i++) {
        q_out[i] = q_work[i];
    }

    /* If converged on first test (iter 0 early exit) and used no fallback,
     * report PERFECT; otherwise report the worst tier encountered. */
    if (converged && worst_status == IK_SOLVED_PERFECT) {
        return IK_SOLVED_PERFECT;
    }

    return worst_status;
}

/* ============================================================================
 * SECTION 14: PUBLIC API UTILITIES
 * ============================================================================ */

void ik_config_init_defaults(IK_LimitsConfig_t* config) {
    if (!config) return;

    /* Hard limits from URDF <limit> tags */
    memcpy(config->lower_limits,      DEFAULT_HARD_LOWER, sizeof(float) * IK_NUM_JOINTS);
    memcpy(config->upper_limits,      DEFAULT_HARD_UPPER, sizeof(float) * IK_NUM_JOINTS);

    /* Soft limits from URDF <safety_controller> for step scaling */
    memcpy(config->soft_lower_limits, DEFAULT_SOFT_LOWER,  sizeof(float) * IK_NUM_JOINTS);
    memcpy(config->soft_upper_limits, DEFAULT_SOFT_UPPER,  sizeof(float) * IK_NUM_JOINTS);

    /* Damping gains — conservative defaults for this arm geometry */
    config->lambda_min               = 0.005f;   /* Minimal damping (well-conditioned) */
    config->lambda_max               = 0.5f;     /* Heavy damping (near singularity)   */
    config->manipulability_threshold = 0.005f;   /* σ transition center                */
    config->sigmoid_sharpness        = 200.0f;   /* Sharp transition for clean feel    */
    config->failsafe_alpha           = 0.1f;     /* Conservative J^T step cap          */

    /* TCP: identity (tool tip = link6 origin) */
    config->tcp_translation.x = 0.0f;
    config->tcp_translation.y = 0.0f;
    config->tcp_translation.z = 0.0f;

    config->tcp_rotation.w = 1.0f;
    config->tcp_rotation.x = 0.0f;
    config->tcp_rotation.y = 0.0f;
    config->tcp_rotation.z = 0.0f;
}

void ik_fk_compute(const float* q,
                   const IK_LimitsConfig_t* config,
                   CartesianPose_t* pose_out)
{
    if (!q || !config || !pose_out) return;

    float R_ee[9], t_ee[3];
    compute_fk_chain(q, config, R_ee, t_ee);

    pose_out->pos.x = t_ee[0];
    pose_out->pos.y = t_ee[1];
    pose_out->pos.z = t_ee[2];

    rot_to_quat(R_ee, &pose_out->ori);
}
