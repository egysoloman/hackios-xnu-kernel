/*
 * annibale_haptic_data.h -- the constants annibale_haptic.c drives the K90 motor with, every one of
 * them read off this phone's device tree (qcom,hv-haptics@f000) or the vendor's qcom-hv-haptics.c
 * (Xiaomi's own for this phone: MiCode Xiaomi_Kernel_OpenSource, branch annibale-w-oss,
 * drivers/input/misc/qcom-hv-haptics.c): the SPMI arbiter's windows and its v7 command words, the
 * three haptics peripherals' ppids, the driver's and pattern engine's registers, the motor's own
 * numbers (period, VMAX, brake samples, waveform shapes) and the FIFO stream iOS's waveform becomes.
 * Pure data, no code; the driver is its only reader -- the state machine, the SPMI layer and the
 * boot-arg levels stay in the .c.
 */
#ifndef _DEV_ANNIBALE_HAPTIC_DATA_H
#define _DEV_ANNIBALE_HAPTIC_DATA_H

/* ---- the SPMI arbiter, version 7 (Linux's spmi-pmic-arb.c: everything >= 0x70000000 is "v7") ------ */

/* the windows of the first controller, the device tree's spmi@c42d000 (reg names as they are there) */
#define ARB_CORE_PHYS           0x0c400000UL
#define ARB_CORE_SIZE           0x003000UL
#define ARB_CNFG_PHYS           0x0c42d000UL
#define ARB_CNFG_SIZE           0x004000UL
#define ARB_CHNLS_PHYS          0x0c500000UL
#define ARB_CHANNEL_SIZE        0x1000UL                /* one write channel of the device tree's 4 MB "chnls" */
#define ARB_OBSRV_PHYS          0x0c440000UL
#define ARB_OBSRV_SIZE          0x0080000UL

#define ARB_VERSION             0x000
#define ARB_FEATURES            0x004                   /* [10:0] the number of channels */
#define ARB_VERSION_7           0x70000000u

#define ARB_SYSTEM              0                       /* who we are to the arbiter: the application processor */
#define APID_MAX                ((ARB_CORE_SIZE - 0x2000) / 4)  /* v7: the map of what each channel is at core+0x2000 */
#define APID_MAP(n)             (0x2000UL + 4 * (n))    /* core: [19:8] the peripheral (slave and function) */
#define APID_OWNER(n)           (4 * (n))               /* cnfg: [2:0] the system that may write through it */

/* the registers of one channel (the same set in the read window at 0x8000*system + 0x20*apid, and in
 * the write window at 0x1000*apid) */
#define CH_CMD                  0x00
#define CH_STATUS               0x08
#define CH_WDATA0               0x10
#define CH_WDATA1               0x14
#define CH_RDATA0               0x18
#define CH_RDATA1               0x1c
#define STATUS_DONE             0x1
#define STATUS_FAILURE          0x2
#define STATUS_DENIED           0x4
#define STATUS_DROPPED          0x8
#define CMD_OPC(opc)            ((uint32_t)(opc) << 27) /* the opcode, the register [11:4] and the bytes - 1 [2:0] */
#define CMD_REG(reg)            (((uint32_t)(reg) & 0xff) << 4)
#define OPC_EXT_WRITEL          0                       /* eight bytes */
#define OPC_EXT_READL           1                       /* ... read */
#define EXT_WRITEL_MAX          8                       /* bytes one Extended Register Write Long carries */
#define OPC_EXT_READ            13                      /* ... read */
#define TRANSACT_TIMEOUT_US     2000

/*
 * The three peripherals' ppids, slave and function as the arbiter's table holds them: the block
 * sits on the PMIH010X at slave 7 -- the device tree's /soc/qcom,spmi@c42d000/qcom,pmih010x@7/
 * qcom,hv-haptics@f000, line 41612 of the merged decompile -- so 7 << 8 | 0xf0 and kin.
 */
#define HAP_DRIVER              0x7f0                   /* the driver: registers 0xf0xx */
#define HAP_PATTERN             0x7f1                   /* its pattern engine: 0xf1xx */
#define HAP_BOOST               0x7f2                   /* its boost regulator: 0xf2xx (only looked at) */
/* ---- the driver block (HAP): what the device tree of this phone says, distilled ------------------- */

#define HAP_CFG_REVISION        0xf000                  /* two bytes, the minor in the low one (read 2) */
#define HAP_CFG_STATUS_DATA     0xf009                  /* two bytes, MSB first: what MOD_STATUS_SEL/XT select */
#define HAP_FIFO_FILL_MSB_MASK  0x1f                    /* HAP530: [4:0] of the MSB, then the LSB: samples in the FIFO */
#define HAP_FIFO_EMPTY_FLAG     (1u << 6)
#define HAP_CFG_HPWR_INTF       0xf00b                  /* [1:0]: 0 disabled (the play and its brake are over), 3 ready */
#define HAP_HPWR_STATUS_MASK    0x03
#define HAP_CFG_FAULT_STATUS    0xf00c
#define HAP_CFG_RT_LRA_IMPED    0xf00e                  /* the motor's impedance, as measured (read 2) */
#define HAP_CFG_INT_RT_STS      0xf010
#define HAP_CFG_EN_CTL          0xf046                  /* bit 7: the module's enable */
#define HAP_EN                  (1u << 7)
#define HAP_CFG_VMAX            0xf048                  /* millivolts / 50 */
#define HAP_CFG_DRV_WF_SEL      0xf049                  /* [1:0] the drive's shape (1 = sine), bit 4: two's complement */
#define HAP_CFG_AUTO_SHUTDOWN   0xf04a                  /* bit 2 EN_WFHOLD_FIFO: the vendor keeps it clear (an empty FIFO drives 0) */
#define HAP_CFG_SPMI_PLAY       0xf04c                  /* [2:0] where the samples come from, bit 3 brake, bit 7 play */
#define HAP_PLAY                (1u << 7)
#define HAP_BRAKE_EN            (1u << 3)
#define HAP_SRC_FIFO            0                       /* the pattern engine's FIFO */
#define HAP_SRC_DIRECT          1                       /* the pattern engine's DIRECT_PLAY amplitude */
#define HAP_CFG_BRAKE_MODE      0xf050                  /* [7:6] brake mode (1 = closed loop), [3:2] sine gain, [1:0] brake shape */
#define HAP_CFG_TLRA_HIGH       0xf05c                  /* the motor's period, two bytes big-endian, steps of 5 us */
#define HAP_CFG_RC_CLK_CAL_COUNT 0xf05e                 /* two bytes, MSB [1:0] first: the RC clock's manual calibration */
#define HAP_CFG_AUTORES_CFG     0xf063                  /* bit 7: auto resonance (closed loop on the motor's period) */
#define HAP_AUTORES_EN          (1u << 7)
#define HAP_CFG_FAULT_CLR       0xf066                  /* HAP530 bits 4, 2, 1, 0: clear zero-cross timeout, short circuit, auto-res error, hpwr ready */
#define HAP_FAULT_ZX_TIMEOUT    (1u << 4)               /* fault status bit 4 on HAP530: no zero crossing of the motor's back-EMF in time */
#define HAP_FAULT_CLR_ALL       0x17
#define HAP_CFG_VMAX_HDRM       0xf067                  /* [6:0] the boost's headroom over VMAX, 50 mV steps */
#define VMAX_HDRM_STEP_MV       50
#define HAP_CFG_MOD_STATUS_SEL  0xf070                  /* with MOD_STATUS_XT: what STATUS_DATA reads */
#define HAP_CFG_MOD_STATUS_XT   0xf071
#define HAP_STATUS_FIFO_SEL     0x05                    /* FIFO_REAL_TIME_STS = 0x8005: SEL 0x05, XT 0x80 */
#define HAP_STATUS_FIFO_XT      0x80
#define HAP_CFG_CAL_EN          0xf072                  /* [3:2] the RC clock's calibration: 1 auto, 2 manual */
#define HAP_CAL_RC_CLK_MASK     0x0c
#define HAP_CAL_RC_CLK_AUTO     (1u << 2)
#define HAP_CAL_RC_CLK_MANUAL   (2u << 2)

#define HAP_PTN_REVISION        0xf100
#define HAP_PTN_FIFO_READY      0xf108
#define HAP_PTN_FIFO_DIN        0xf120                  /* four samples a write: a 1-byte write mid-stream makes the HW pad zeros */
#define HAP_FIFO_DIN_NUM        4
#define HAP_PTN_FIFO_PLAY_RATE  0xf124                  /* [3:0] the FIFO's rate: 0 one sample a motor period, 8 = 8 kHz PCM */
#define HAP_FIFO_RATE_MASK      0x0f
#define HAP_FIFO_RATE_T_LRA     0
#define HAP_FIFO_RATE_8KHZ      8
#define HAP_PTN_DIRECT_PLAY     0xf126                  /* the amplitude the motor is driven at, 0..255 */
#define HAP_PTN_MEM_OP_ACCESS   0xf12d                  /* bit 0: flush the FIFO (written 1 then 0) */
#define HAP_MEM_FLUSH_RELOAD    0x01
#define HAP_PTN_BRAKE_SAMPLES   0xf170                  /* eight steps, the device tree's ff 3f 1f padded with 0 */
#define HAP_PTN_MMAP_FIFO       0xf1a0                  /* bit 7 the FIFO exists, [6:0] its length / 64 - 1 */
#define HAP_MMAP_FIFO_ALL       0xff                    /* all 8192 bytes of HAP530's memory: nothing is preloaded */
#define HAP_FIFO_BYTES          8192

/* ---- the boost regulator block (HAP_BOOST): PMIH010X function 0xf2 -------------------------------- */
#define HAP_BOOST_REVISION      0xf200
#define HAP_BOOST_STATUS        0xf208                  /* bit 7: boost ready / VREG_OK */
#define HAP_BOOST_VREG_OK       (1u << 7)
#define HAP_BOOST_HW_CTRL       0xf241                  /* bit 0: follow haptics play state */
#define HAP_BOOST_EN_CTL        0xf246                  /* bit 7: the module's enable */
#define HAP_BOOST_EN            (1u << 7)

#define VIB_CAL_F0_DECIDHZ      1737                    /* K90 persist calibration vib_cal_f0 = 173.7 Hz */
#define VIB_CAL_Z_MOHM          8000                    /* K90 persist calibration vib_cal_z = 8000 mOhm */
#define LRA_PERIOD_US           5714                    /* the device tree's lra-period-us 0x1652 */
#define VMAX_MV                 1300                    /* its vmax-mv 0x514: DIRECT_PLAY's (Android's constant effect) */
#define WF_VMAX_MV              3600                    /* its wf-vmax-mv 0xe10: every effect_N and primitive_N */
#define CUSTOM_VMAX_MV          8300                    /* its custom_vmax_mv 0x206c: the vendor's streamed FIFO effects */
#define VMAX_STEP_MV            50
#define RC_CLK_CAL_COUNT        0x23a                   /* its lra-f0-cal-count: the vendor's count when no f0 is measured */

static uint8_t brake_samples[8] = { 0xff, 0x3f, 0x1f, 0x00, 0x00, 0x00, 0x00, 0x00 };

/* ---- hv_haptic=4: iOS's waveform streamed into the FIFO as 8 kHz PCM (annibale_haptic_stream.inc) --- */

#define STREAM_RATE_HZ          8000                    /* the FIFO's F_8KHZ, the vendor HAL's rate for its effect streams */
#define STREAM_RING             4096                    /* samples queued between iOS's writes and the FIFO: 512 ms */
#define SILENT_BELOW            256                     /* of 32768: samples no larger are silence */
#define STREAM_GAP_US           20000                   /* this much silence ends a burst (the next one gets a fresh window) */
#define TRANSIENT_US            (6 * LRA_PERIOD_US)     /* the longest effect_N of the device tree: six periods at wf-vmax */
#define STREAM_LOOKAHEAD_US     3000                    /* how far ahead the strength curve sees: past a 112 Hz sine's first peak */
#define STREAM_CYCLE_US         5333                    /* iOS writes the actuator 256 frames at a time (the plug-in's log) */
#define STREAM_PREROLL_US       (2 * STREAM_CYCLE_US)   /* queued before the FIFO plays: one late write of iOS's covered */
#define STREAM_IDLE_US          (3 * STREAM_CYCLE_US)   /* no write from iOS for this long, and its burst is over */
#define STREAM_FEED_MAX         256                     /* samples written to the FIFO per pass of the thread */

/*
 * The strength curve of a burst's transient window: out = in^0.4428 of full scale (Q16, k/32 of full
 * scale, interpolated; linear under 2/32). CoreHaptics' taps of intensity 1.0, 0.6 and 0.3 reached
 * the actuator at 12417, 6391 and 2596 of 32768 (sound_test haptic, run kernel-12377-s2b); the curve
 * puts them at 1 : 0.75 : 0.5, the ratio of the Android HAL's STRONG, MEDIUM and LIGHT magnitudes
 * (0x7fff, 0x5fff, 0x3fff: vendor/qcom/opensource/vibrator VibratorOL), which scale the vendor's VMAX.
 */
static const uint16_t strength_curve[33] = {
	0, 9600, 19199, 22975, 26097, 28807, 31229, 33435, 35472, 37371, 39156, 40843, 42448, 43979, 45446, 46856,
	48214, 49526, 50796, 52027, 53222, 54384, 55516, 56619, 57697, 58749, 59778, 60786, 61772, 62740, 63689, 64620,
	65535,
};

#define HAPTIC_MAX_MS           1000                    /* no vibration longer, then rest for as long */
#define TOLD_EVENTS             64                      /* streams told in the log (a tour of the home screen makes some 30) */

#endif /* _DEV_ANNIBALE_HAPTIC_DATA_H */
