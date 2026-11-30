#ifndef MARSDOG_LOWSTATE_H
#define MARSDOG_LOWSTATE_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MARSDOG_LOWSTATE_TOPIC "rt/marsdog/lowstate_v1"
#define MARSDOG_LOWSTATE_DEFAULT_DOMAIN 42u
#define MARSDOG_JOINT_COUNT 14u
#define MARSDOG_JOINT_FEEDBACK_VALID 1u
#define MARSDOG_JOINT_STATUS_VALID 2u
#define MARSDOG_IMU_ACCEL_VALID 1u
#define MARSDOG_IMU_GYRO_VALID 2u
#define MARSDOG_IMU_ORIENTATION_VALID 4u

typedef struct {
    uint64_t session_id, sample_sequence;
    double snapshot_mono_s;
    double q_rad[14], dq_rad_s[14], tau_driver_nm[14], feedback_mono_s[14];
    uint64_t feedback_seq[14];
    uint32_t joint_flags[14], fault_code[14];
    double acc_m_s2[3], gyro_rad_s[3], orientation_wxyz[4], imu_mono_s[3];
    uint64_t imu_seq[3];
    uint32_t imu_flags;
} marsdog_lowstate_v1;

typedef struct marsdog_reader marsdog_reader;

/* Return 0 on success, or a negative DDS status. */
int marsdog_lowstate_open(uint32_t domain, marsdog_reader **out);
/* Return 1 for a new snapshot, 0 if none is ready, or a negative status. */
int marsdog_lowstate_take(marsdog_reader *reader, marsdog_lowstate_v1 *out, size_t out_size);
void marsdog_lowstate_close(marsdog_reader *reader);

#ifdef __cplusplus
}
#endif
#endif
