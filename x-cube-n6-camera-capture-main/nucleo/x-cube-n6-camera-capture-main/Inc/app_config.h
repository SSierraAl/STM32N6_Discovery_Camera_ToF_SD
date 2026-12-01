/**
 ******************************************************************************
 * @file    app_config.h
 * @author  GPM Application Team (cleaned for standalone snapshot mode)
 *
 * @brief   Central configuration for standalone camera snapshot capture.
 *
 *   This project captures images from the CMW-IMX335 camera on the
 *   NUCLEO-N657X0-Q board and stores them as raw YUV422 frames on an
 *   SD card via raw block I/O (no FileX/fatfs filesystem needed).
 *
 *   Flow:
 *     Boot → Init SD card → Wait for USER button (PC13)
 *       → Power on camera → Discard N warmup frames → Capture frame #N+1
 *       → Save to SD → Power off camera → Wait for next press
 ******************************************************************************
 */
#ifndef APP_CONFIG
#define APP_CONFIG

/* ================================================================
   SECTION 1: CAMERA CAPTURE PARAMETERS
   Change these to adjust snapshot behavior.
   ================================================================ */

#ifndef CAPTURE_MODE
#define CAPTURE_MODE            4
#endif

/** Capture mode for ToF-triggered photography.
     0 = ON-DEMAND  — Legacy button/manual single-frame mode. //Validated !
    1 = CONTINUOUS — Camera always running in continuous mode at low resolution.
                 On trigger: grab one completed frame while pipe stays running.
                 Used with ToF enabled.
     4 = CALLBACK-BATCH — Camera init+warmup ONCE at boot, stays in standby between triggers.
                     On ToF trigger: wake → start continuous pipe → warmup using FRAME EVENT CALLBACK
                     (g_frame_event_count incremented by DCMIPP ISR) → capture N frames WITHOUT
                     stopping the pipe between them → memcpy each frame as callback fires →
                     stop pipe once at end → return to standby.
                     Continuous capture avoids restart tearing; motion blur still depends on exposure.
                     Uses the SAME callback infrastructure as STANDBY-BATCH but eliminates
                     the Stop/Restart tearing that causes blurry frames.
     Snapshot mode is the same as ON-DEMAND (CAPTURE_MODE = 0). */


/** Camera output size (legacy CAM_BINNING name).
     0 = 2592x1944 output; 1 = 1296x972 output via DCMIPP scaling.
     The IMX335 still reads full resolution: this is not sensor binning
     and does not shorten rolling-shutter readout. */
#ifndef CAM_BINNING
#if CAPTURE_MODE == 1  || CAPTURE_MODE == 4
#define CAM_BINNING          1
#else
#define CAM_BINNING          0
#endif
#endif

/** Capture one full-color frame and derive the overview and crop from it. */
#ifndef CAM_OVERVIEW_CROP
#define CAM_OVERVIEW_CROP (CAPTURE_MODE == 4)
#endif
#ifndef CAM_NATIVE_ROI
#define CAM_NATIVE_ROI (CAPTURE_MODE == 4 && !CAM_OVERVIEW_CROP)
#endif
#if CAM_OVERVIEW_CROP
#if CAPTURE_MODE != 4 || CAM_NATIVE_ROI
#error "Overview and crop require mode 4 and exclusive ownership of Pipe 1"
#endif
/** IMX335 full-field dimensions for the DMA source. */
#define CAM_FULL_WIDTH 2592U
#define CAM_FULL_HEIGHT 1944U
/** ANSI backgrounds on human-readable module tags. Set to 0 for plain
    serial logs or tools that expect exact bracket prefixes. CSV stays plain. */
#ifndef APP_LOG_ANSI_COLORS
#define APP_LOG_ANSI_COLORS 1
#endif
#if APP_LOG_ANSI_COLORS != 0 && APP_LOG_ANSI_COLORS != 1
#error "APP_LOG_ANSI_COLORS must be 0 or 1"
#endif
/** Saved overview divisor. The detector always receives the native source. */
#ifndef CAM_FIRST_IMAGE_DIVISOR
#define CAM_FIRST_IMAGE_DIVISOR 2U
#endif
#if CAM_FIRST_IMAGE_DIVISOR < 1 || CAM_FIRST_IMAGE_DIVISOR > 4
#error "CAM_FIRST_IMAGE_DIVISOR must be 1, 2, 3 or 4"
#endif
#define CAM_FIRST_IMAGE_WIDTH  (CAM_FULL_WIDTH / CAM_FIRST_IMAGE_DIVISOR)
#define CAM_FIRST_IMAGE_HEIGHT (CAM_FULL_HEIGHT / CAM_FIRST_IMAGE_DIVISOR)

/** Detector selection for the native crop. The external backend is project supplied. */
#define CAM_CROP_DETECTOR_WHITE 0
#define CAM_CROP_DETECTOR_EXTERNAL 1
#ifndef CAM_CROP_DETECTOR
#define CAM_CROP_DETECTOR CAM_CROP_DETECTOR_WHITE
#endif
#if CAM_CROP_DETECTOR != CAM_CROP_DETECTOR_WHITE && CAM_CROP_DETECTOR != CAM_CROP_DETECTOR_EXTERNAL
#error "Invalid CAM_CROP_DETECTOR"
#endif
/** Discard this many frames after wake before retaining the full frame. */
#ifndef CAM_FULL_WARMUP_FRAMES
#define CAM_FULL_WARMUP_FRAMES 5U
#endif
/** Native pixels of context around the detected object. */
#ifndef CAM_DYNAMIC_CROP_MARGIN
#define CAM_DYNAMIC_CROP_MARGIN 96U
#endif
/** Legacy compatibility switch. The validation pipeline always saves an
    overview with an accepted target. Retained for older build configurations. */
#ifndef CAM_SAVE_CROP_OVERVIEW
#define CAM_SAVE_CROP_OVERVIEW 1
#endif
/** Maximum age of the last saved position eligible for duplicate suppression (ms). */
#ifndef CAM_TRACK_MAX_GAP_MS
#define CAM_TRACK_MAX_GAP_MS 20000U
#endif
/** Minimum center displacement to save again, in native 5 MP pixels.
    Set to 0 to disable distance-based suppression. */
#ifndef CAM_TRACK_MIN_DISTANCE_PX
#define CAM_TRACK_MIN_DISTANCE_PX 64U
#endif
/** White-background detector thresholds in YUYV luma units and grid cells. */
#define CAM_ROI_GRID_STEP 16U
#define CAM_ROI_WHITE_MIN 128U
#define CAM_ROI_LUMA_DELTA 26U
#define CAM_ROI_MIN_COMPONENT 3U
#define CAM_ROI_MAX_FOREGROUND_PCT 30U
/** Bench fixture mark in native pixels. Set MAX_SIZE to 0 for a clean or moved background.
    Only isolated components no larger than MAX_SIZE and wholly within +/-32 px
    of this measured location are ignored. Larger objects crossing it remain eligible. */
#ifndef CAM_ROI_FIXED_MARK_MAX_SIZE
#define CAM_ROI_FIXED_MARK_MAX_SIZE 32U
#endif
#ifndef CAM_ROI_FIXED_MARK_X
#define CAM_ROI_FIXED_MARK_X 1264U
#endif
#ifndef CAM_ROI_FIXED_MARK_Y
#define CAM_ROI_FIXED_MARK_Y 1200U
#endif
/** Fixed PSRAM budget for one native-scale crop and detector scratch. */
#define CAM_BURST_CROP_BYTES (2U * 1024U * 1024U)
/** Reject captures with a median brightness shift beyond this range. */
#define CAM_ROI_MAX_REFERENCE_SHIFT 32
#if CAM_FULL_WARMUP_FRAMES < 1 || CAM_SAVE_CROP_OVERVIEW < 0 || CAM_SAVE_CROP_OVERVIEW > 1 || \
    CAM_TRACK_MAX_GAP_MS < 1 || CAM_TRACK_MIN_DISTANCE_PX > CAM_FULL_WIDTH
#error "Invalid camera capture or photo selection settings"
#endif
#endif
#if CAM_NATIVE_ROI
#define CAM_NATIVE_ROI_X 976
#define CAM_NATIVE_ROI_Y 584
#define CAM_NATIVE_ROI_W 640
#define CAM_NATIVE_ROI_H 768
#if CAPTURE_MODE != 4 || CAM_NATIVE_ROI_W < 16 || CAM_NATIVE_ROI_H < 4 || \
    CAM_NATIVE_ROI_X < 0 || CAM_NATIVE_ROI_Y < 0 || \
    CAM_NATIVE_ROI_X % 2 || CAM_NATIVE_ROI_Y % 2 || \
    CAM_NATIVE_ROI_W % 16 || CAM_NATIVE_ROI_H % 2 || \
    CAM_NATIVE_ROI_X + CAM_NATIVE_ROI_W > 2592 || \
    CAM_NATIVE_ROI_Y + CAM_NATIVE_ROI_H > 1944
#error "Native ROI requires mode 4 and an aligned window inside 2592x1944"
#endif
#elif CAPTURE_MODE == 4 && CAM_BINNING != 1
#error "Full-resolution testing requires CAPTURE_MODE=0; Mode 4 keeps half-size buffers"
#endif

#ifndef RTC_ENABLE
#define RTC_ENABLE 1
#endif
#ifndef RTC_PRINT_TIME
#define RTC_PRINT_TIME 1
#endif
/* Provision once with the intended UTC time, then disable and reflash.
   No automatic build-time setting: normal boots preserve battery-backed time. */
#ifndef RTC_SET_ON_BOOT
#define RTC_SET_ON_BOOT 0
#endif
#ifndef RTC_SET_UTC
#define RTC_SET_UTC "2026-10-22T18:00:23Z"
#endif

/** Snapshot resolution (auto-calculated from CAM_BINNING).
    YUV422 format = 2 bytes per pixel */
#if CAM_NATIVE_ROI
    #define SNAP_WIDTH  CAM_NATIVE_ROI_W
    #define SNAP_HEIGHT CAM_NATIVE_ROI_H
#elif CAM_BINNING == 1
    #define SNAP_WIDTH       1296   /* Half-size output: 2592/2 */
    #define SNAP_HEIGHT      972    /* Half-size output: 1944/2 */
#else
    #define SNAP_WIDTH       2592   /* Full resolution */
    #define SNAP_HEIGHT      1944   /* Full resolution */
#endif

/** Camera frame rate (FPS).
    Valid values depend on resolution:
      - 640x480  : 30 or 60 FPS
      - 1024x768 : 30 FPS only
      - 1920x1080: 15 or 30 FPS
      - 2592 x 1944 max */
#define SNAP_FPS             30

/** Number of warmup frames to discard after camera power-on.
     The IMX335 sensor outputs garbage on the first frames.
     REDUCED FROM 11 → 8: Saves ~133ms per capture (33ms saved per frame).
     CRITICAL: Each warmup frame = ~33ms of delay where the insect can move!
     If images have green tint on first few captures, increase this value. */
#define SNAP_WARMUP_FRAMES    8  //11 is working

/** Maximum time to wait for warmup + capture frames (milliseconds). */
#define SNAP_TIMEOUT_MS      200

/* ================================================================
   SECTION 1B: CAMERA IMAGE QUALITY (exposure, gain, brightness)
   Tune these to match your lighting conditions.
   ================================================================ */

/** Exposure policy: 0 = AUTO, 1 = MANUAL, 2 = FREEZE.
    Mode 4 IMX335: AUTO uses ISP AEC; MANUAL disables ISP AEC in
    imx335_isp_param_conf.h and applies the values below after start/wake.
    FREEZE is unsupported by the IMX335 middleware; do not use it here.
    Shared exposure/gain defaults apply to all capture modes. */
#ifndef CAM_EXPOSURE_MODE
#define CAM_EXPOSURE_MODE    1
#endif

/** Physical register diagnostics, only compiled into Mode 4.
    Reads use the shared I2C arbiter, after pipe stop and sensor standby.
    Disable for final timing measurements. These are end-state readings,
    not exposure metadata for each saved frame. */
#ifndef CAM_SENSOR_REG_DEBUG
#define CAM_SENSOR_REG_DEBUG  0
#endif

/** Manual exposure in microseconds, applied when CAM_EXPOSURE_MODE is 1.
    11000 us = 11 ms. In overview/crop mode both saved images come from the
    same native exposure. The overview is reduced only after acquisition.
    Shorter integration reduces motion blur but collects less light.
    CMW_CAMERA_GetExposure returns a cache. Check AFTER_FULL_STANDBY for
    estimated integration from physical registers after capture. */
#ifndef CAM_EXPOSURE_VALUE
#define CAM_EXPOSURE_VALUE   11000
#endif

/** Manual sensor gain in millidecibels, quantized down in 300 mdB steps.
    6000 = 6 dB (approximately 2x signal); 12000 = 12 dB (~4x).
    8 rounds to 0 dB, NOT 8x. Range 0..72000; analog range ends at 30000.
    13000 mdB requests 13 dB and produces 12900 mdB (register 43).
    In overview/crop mode this sensor gain applies to the shared native
    exposure. Averaging pixels in the overview can make noise less visible.
    Clean-build and flash after changes. Compiler -D overrides can replace
    these guarded defaults. Verify requested and physical-register logs. */
#ifndef CAM_GAIN_VALUE
#define CAM_GAIN_VALUE       13000
#endif


/** Brightness adjustment.
    Range: depends on sensor (typically -128 to +127).
    0 = default. Positive = brighter, negative = darker.
    Default: 0 */
#define CAM_BRIGHTNESS       0

/** Contrast adjustment.
    0 = default. Use small positive values only if the image looks flat.
    Default: 0 */
#define CAM_CONTRAST         0

/** Anti-flicker mode (for AC-powered lighting).
    0 = disabled, 1 = 50Hz (EU), 2 = 60Hz (US/Japan), 3 = auto
    If images have horizontal banding under fluorescent lights,
    set this to match your mains frequency.
    Default: 0 (disabled) */
#define CAM_ANTI_FLICKER     0

/* ================================================================
   SECTION 2: MEMORY / BUFFER SIZES (auto-calculated)
   Do NOT change unless you understand PSRAM layout.
   ================================================================ */

/** Frame buffer size in bytes = width * height * 2 (YUV422) */
#define SNAP_FRAME_SIZE      (SNAP_WIDTH * SNAP_HEIGHT * 2)

/** Maximum PSRAM buffer for snapshot capture (same as frame size) */
#if CAM_OVERVIEW_CROP
#define MAX_SNAP_FRAME_SIZE (CAM_FULL_WIDTH * CAM_FULL_HEIGHT * 2U)
#else
#define MAX_SNAP_FRAME_SIZE SNAP_FRAME_SIZE
#endif

/* ================================================================
   SECTION 3: SD CARD STORAGE PARAMETERS
   ================================================================ */

/** SD card block size (standard) */
#define SD_BLOCK_SIZE        512

/** Header size prepended to each frame on SD card (bytes) */
#define SD_IMG_HEADER_SIZE   64

/** Total blocks per snapshot = ceil((header + frame) / 512) */
#define SD_BLOCKS_PER_SNAP   ((SD_IMG_HEADER_SIZE + SNAP_FRAME_SIZE + SD_BLOCK_SIZE - 1) / SD_BLOCK_SIZE)

/** First SD block used for snapshots (leaves blocks 0..3071 free) */
#define SD_SNAP_BASE_BLOCK   3072

/** Number of SD blocks written per HAL_SD_WriteBlocks call.
    For 5MP (10MB) = 19684 blocks total:
    - 32 blocks/call = 615 HAL calls (safer for slow cards)
    - 64 blocks/call = 307 HAL calls
    - 128 blocks/call = 154 calls (too aggressive, causes CRC errors)

    SD card needs time between batches for internal flash programming.
    Use smaller batches + longer waits = more reliable. */
#define SD_BATCH_WRITE_BLOCKS 1024 //128 in but mode - 64 in batch mode is  more safe

/** Minimum inter-batch recovery gap (milliseconds).
    After the SD card reports TRANSFER-ready (via CMD13 poll), we wait this
    many additional milliseconds before sending the next write command. The
    card's CMD13 "ready" status is optimistic — the host controller reports
    ready before the internal NAND flash erase/program cycles complete.
    Without this gap, STA=0x5000 (Data CRC timeout) errors occur on many
    SDXC cards when the next write arrives too early.

    Recommended values:
    - 15ms: good balance of speed and reliability (default)
    - 20ms: more reliable for slower/failing cards
    -  0ms: fastest but may cause CRC errors on some cards
    - 30ms+: only if you still see CRC failures at 20ms */
#define SD_BATCH_RECOVERY_GAP_MS  0 //5 but version - 30 batch mode  is more safe together with 64

/** Maximum snapshots that can be stored before SD card overflow.
    For a 32 GB SDHC card (64,000,000 blocks):
    (64,000,000 - 3072) / 19,643 ≈ 3,257 snapshots max.
    This is a safety constant; the actual limit depends on card size. */
#define SD_MAX_SNAPSHOTS       15000

/* ================================================================
   SECTION 4: CAPTURE MODE SELECTION
   ================================================================ */



/* ================================================================
    SECTION 5D: CALLBACK-BATCH PARAMETERS (CAPTURE_MODE = 4)
    ================================================================ */

/** Callback-based batch capture: uses DCMIPP frame event callback (ISR-driven)
     to know exactly when each frame is ready. The pipe runs continuously through
     the entire batch — no Stop/Restart between frames = no tearing = ALL frames sharp.
     
     Flow on trigger:
       Wake sensor (20ms) → Start pipe → Wait for warmup frames via callback →
       For each capture frame: wait for callback → memcpy → repeat →
       Stop pipe once → Return to standby
     
     Timing: warmup(N) + capture(M) frames at ~33ms each = (N+M)*33ms total.
     With CALLBACK_WARMUP=5 and CALLBACK_FRAMES=3: ~264ms from wake to SD write. */
#ifndef CALLBACK_WARMUP_FRAMES
#define CALLBACK_WARMUP_FRAMES   13   /* Frames to discard after wake (callback-based) */
#endif
#ifndef CALLBACK_FRAMES
#define CALLBACK_FRAMES          2   /* Number of frames to capture per trigger */
#endif
#if CAM_NATIVE_ROI && (CALLBACK_WARMUP_FRAMES < 2 || CALLBACK_FRAMES < 1)
#error "Native ROI double-buffering needs at least two warmup frames and one retained frame"
#endif
#define CALLBACK_WAKE_TIMEOUT_MS 1000  /* Max wait for wake + warmup + capture */

/** Total PSRAM needed for callback batch: CALLBACK_FRAMES × frame_size
     At 1296x972 YUV422: 3 × 2.5MB = 7.5MB (fits in 16MB PSRAM) */
#define CALLBACK_BUF_SIZE        (CALLBACK_FRAMES * SNAP_FRAME_SIZE)

/* ================================================================
    SECTION 5B: BATCH CAPTURE PARAMETERS
    ================================================================ */

/** Number of frames captured per insect detection event.
     Each frame is stored in PSRAM (batch_buf), then written to SD sequentially.
     More frames = higher chance of at least one sharp image, but more PSRAM used
     and longer total SD write time (happens AFTER capture, so insect can leave).

     PSRAM usage: BATCH_FRAMES × SNAP_FRAME_SIZE
       - 1296x972@YUV422 (2.4MB/frame): 3 frames = 7.2MB, 5 frames = 12MB
       - 2592x1944@YUV422 (9.6MB/frame): 3 frames = 28.8MB, 5 frames = 48MB


     Recommended: 3 (good balance), 5 (max data, still fast) */
#define BATCH_FRAMES             3

/** For CALLBACK-BATCH mode (CAPTURE_MODE=4): override BATCH_FRAMES to use CALLBACK_FRAMES.
     This ensures app_thread.c uses the correct frame count for SD storage. */
#if CAPTURE_MODE == 4
#undef BATCH_FRAMES
#define BATCH_FRAMES             CALLBACK_FRAMES
#endif

/** Total batch buffer size in bytes = BATCH_FRAMES × SNAP_FRAME_SIZE.
    This buffer is allocated in PSRAM and holds all frames for one detection event. */
#if CAM_OVERVIEW_CROP
#define BATCH_BUF_SIZE CAM_BURST_CROP_BYTES
#else
#define BATCH_BUF_SIZE (BATCH_FRAMES * SNAP_FRAME_SIZE)
#endif

/* ================================================================
   SECTION 5: BUTTON / LED PARAMETERS
   ================================================================ */

/** Debounce time for USER button press detection (milliseconds).
    Reduced from 50 to 20 for faster response. */
#define BTN_DEBOUNCE_MS      20
/* CAPTURE_MODE is defined above so CAM_BINNING sees it early. */
/** Delay between button poll iterations (milliseconds).
    Reduced from 30 to 10 for faster detection. */
#define BTN_POLL_DELAY_MS    10

/* ================================================================
   SECTION 5: LEGACY SYMBOLS (keep for compatibility with app.c)
   UVC/JPEG code still references these even in standalone mode.
   ================================================================ */

/** Legacy UVC stream table (not used in standalone, but referenced by app.c) */
#define IMG_STREAMS {{UVCL_PAYLOAD_UNCOMPRESSED_YUY2, 640, 480, 30}}

/** Legacy max frame size (used by app.c / app_jpg.c buffer allocation).
    In STANDALONE_MODE this is only for compatibility — actual snapshot
    buffer size is controlled by MAX_SNAP_FRAME_SIZE. */
#ifndef STANDALONE_MODE
#define MAX_IMG_FRAME_SIZE (800 * 480 * 2)
#else
#define MAX_IMG_FRAME_SIZE (0)  /* UVC buffers not allocated in standalone */
#endif

/* ================================================================
   SECTION 7: PERFORMANCE DEBUG / TIMING CONTROL
   ================================================================ */

/** Enable detailed performance timing prints.
    0 = Minimal prints (production: only total time per snapshot)
    1 = Standard prints (phase breakdown: camera init, capture, SD write)
    2 = VERBOSE prints (sub-phase timing: exposure config, warmup, per-batch SD, cache ops)
    3 = DEBUG prints (everything + per-block SD timing + wait-state analysis)

    For bottleneck analysis, use level 2 or 3.
    For production deployment, use level 0. */
#ifndef PERF_DEBUG_LEVEL
#define PERF_DEBUG_LEVEL         1 /* capture/SD profiling; revert to 0 for deployment */
#endif

/** When PERF_DEBUG_LEVEL >= 2, print SD batch timing every N batches.
    Set to 1 for every batch (very verbose), 4 for every 4th batch. */
#define PERF_SD_BATCH_PRINT_EVERY  0

/** Track cumulative waiting time for SD card ready states.
    When enabled, the final summary will show total time spent waiting
    for the card to be ready vs blocking HAL write time. */
#ifndef PERF_TRACK_SD_WAIT_TIME
#define PERF_TRACK_SD_WAIT_TIME    1 /* aggregate SD ready/write/gap durations */
#endif

/** Print a performance summary after each complete capture cycle.
    Shows: phase breakdown, bottleneck identification, throughput MB/s. */
#ifndef PERF_PRINT_SUMMARY
#define PERF_PRINT_SUMMARY         1  /* print one summary per successful capture */
#endif

/** TABLE CONTENT: 0=one line, 1=basic table, 2=full table with SD details.
    Independent of PERF_DEBUG_LEVEL (application log verbosity). */
#ifndef PERF_REPORT_DETAIL
#define PERF_REPORT_DETAIL         2 /* include SD breakdown */
#endif
#if PERF_REPORT_DETAIL < 0 || PERF_REPORT_DETAIL > 2
#error "PERF_REPORT_DETAIL must be 0, 1 or 2"
#endif
#ifndef PERF_CAMERA_FRAME_LOG
#define PERF_CAMERA_FRAME_LOG      0
#endif
#ifndef PERF_PRINT_STATS
#define PERF_PRINT_STATS           0
#endif

/** Maximum number of snapshots to track for running statistics.
    Set to 0 for no stats, 10 for average over last 10 captures. */
#ifndef PERF_STATS_WINDOW
#define PERF_STATS_WINDOW          10
#endif

/* ================================================================
   SECTION 8: WS2812 ILLUMINATION CONFIGURATION
   ================================================================ */

/** Illumination mode:
    0 = ALWAYS_ON  — LEDs stay on continuously (power hungry, not recommended)
    1 = CAPTURE    — LEDs turn on at detection, stay on during full camera
                      capture cycle (warmup + frame grab + SD write), then off.
                      Uses FlashStart/FlashStop (non-blocking).
                      This is the CORRECT mode for insect capture!
    2 = INDICATOR  — LEDs flash briefly on detection only (no illumination) */
#define WS2812_MODE                1

/** Illumination ON duration in milliseconds.
    NOTE: With FlashStart/FlashStop approach (WS2812_MODE=1), this value
    is NOT used. LEDs stay on for the exact duration of the capture cycle
    (determined by semaphores, not timers).
    Kept here for backward compatibility with WS2812_Illuminate(). */
#define WS2812_ILLUMINATION_MS     800

/** Illumination brightness (0-100%).
    During capture: LEDs run at this brightness.
    Higher = brighter image but more power consumption.
    At 100%: Maximum LED output
    At 50%:  Half brightness (may need higher camera gain to compensate)

    TUNING NOTE (2026-07-16): raised from 10% - at only 10% brightness combined
    with an ultra-short exposure, the sensor was starved of light, forcing high
    gain and visible noise that looked like blur. WS2812_MODE=1 only flashes the
    LEDs for the duration of one capture burst (not continuously), so running
    brighter here has negligible power/thermal impact. Brightness is applied as
    RGB value scaling (not time-based PWM), so it stays perfectly in sync with
    even very short camera exposures - safe to raise further if still too dark. */
#define WS2812_ILLUMINATION_BRIGHTNESS  100

/** Illumination color (0xRRGGBB; driver converts once to WS2812 GRB).
    White (0xFFFFFF): Maximum illumination for camera — RECOMMENDED
    Green (0x00FF00): Insects less sensitive, more natural behavior
    Red (0xFF0000): Least disruptive to insects but camera needs more gain */
#define WS2812_ILLUMINATION_COLOR       0xC8B080//0xD0E654//0xA0FF28

/** Visual indicator flash (optional).
    After illumination stops, flash LEDs briefly to confirm detection.
    0 = No indicator (silent operation)
    50-200ms = Brief visual confirmation */
#define WS2812_INDICATOR_MS          0

/* ================================================================
   SECTION 8B: TOF TEST MODE (on-site commissioning)
   ================================================================
   1 = TEST MODE: ToF-only build. At boot the CAMERA and the SD CARD
       are never initialized and camera_task / storage_task are never
       created (see main.c), so no photo can be taken and the card is
       never touched. Sensor setup and baseline learning use the normal
       path. With HIGH_SENS_TEST=1 and HIGH_SENS_CAMERA=1, the same 4x4
       detector runs in both modes; the legacy camera-activation refresh is
       disabled for that detector. On detection NO photo is taken and NOTHING is
       saved. Instead:
         - console: list of affected zones
           (zone numbers show WHERE in the FOV the target was, so
           sensor position/orientation can be validated)
         - RED board LED ON for TEST_TOF_LED_MS, then off
           (the WS2812 strip is NOT used in test mode)
       Use for: on-site positioning of the sensor, watching insects
       at different speeds, calibrating detection thresholds.
       NOTE: requires CAPTURE_MODE != 0 (ToF is disabled in mode 0).
   0 = PRODUCTION: normal capture + SD save on detection. */
#define TEST_TOF_MODE               0

/* Temporary 4x4 zone survey; 0 restores the original ZFRAME records used
   by the telemetry app. Previous value in the survey build: 1.
   Before that build, this option did not exist. */
#define VL53L5CX_DET_ZONE_SURVEY     0

/* Validated single-sensor 4x4 detector in TEST_TOF_MODE.
   Previous value: absent (raw 6% signal / 60 motion, retriggered every cooldown).
   Dual-sensor and 8x8 modes keep their existing detector. */
#define VL53L5CX_DET_HIGH_SENS_TEST  1

/* Run the same per-zone detector when TEST_TOF_MODE=0 (camera + SD).
   Set to 0 to select the previous camera-only temporal filter. Previous
   value: absent; the camera always used that previous filter. This switch
   has no effect in TEST_TOF_MODE, dual-sensor mode or 8x8. */
#define VL53L5CX_DET_HIGH_SENS_CAMERA  1


/** RED LED indication duration in TEST_TOF_MODE (ms). */
#define TEST_TOF_LED_MS              300

/* ================================================================
   SECTION 9: TOF DETECTION (VL53L5CX)
   All ToF tuning parameters (moved from vl53l5cx_detection.h,
   which now includes this file). See docs/firmware-guide.md at repository root.
   ================================================================ */

/** ToF operating mode.
    0 = Single sensor mode: camera ToF always on, standard VL53L5CX_Update() loop
    1 = Dual sensor mode:
        - External sensor (secondary, placed before FOV) is continuously ON
        - Camera ToF (primary sensor) is in SLEEP mode by default
        - When external sensor detects motion/signal drop, it wakes the camera ToF
        - Camera ToF stays active for DUAL_WAKE_DURATION_MS, then returns to sleep */
#define VL53L5CX_DUAL_SENSOR              0

/** I2C addresses — DOCUMENTATION ONLY (the code hardcodes them):
    Primary (camera ToF):  0x29 (7-bit) — set in VL53L5CX_Init()
    External (guardian):   0x31 (7-bit) = 0x62 in the 8-bit "write"
                           convention — set in VL53L5CX_External_Init()
    (the platform layer left-shifts the stored value by 1, see Src/platform.c)
    To re-address a sensor: edit the .c call site AND these defines. */
#define VL53L5CX_PRIMARY_ADDRESS          0x29
#define VL53L5CX_EXTERNAL_ADDRESS         0x62

/** Camera ToF wake duration (ms).
    When the external sensor detects something, the camera ToF is woken up
    and remains active for this duration before returning to sleep mode. */
#define VL53L5CX_DUAL_WAKE_DURATION_MS    5000

/** PRIMARY baseline refresh strategy across the sleep/wake cycle
    (dual mode only). Pick ONE of the VL53L5CX_BASELINE_* values below:
    - QUICK_WAKE (1): wake -> learn immediately -> ACTIVE. The internal
        baseline engine is cold again after ST sleep and the first frames
        after wake are biased (field observation), so a fresh reference
        is learned before the active window starts.
    - PRE_SLEEP (2): no learn on wake (fastest wake, ~0.4 s); the
        baseline is learned at the end of the active window, right
        before parking, when the engine is fully warm. The next wake
        then starts detecting immediately against that reference.
        Risk: a target still present at timeout gets baked into the
        baseline. The first cycle after boot uses the init-time learn.
    - NO_REFRESH (3): no learn on wake or before sleep — the sleep/wake
        cycle never refreshes the primary baseline (fastest wake); it
        comes only from boot init, periodic/adaptive refresh, and the
        manual button.
    The manual button refresh (VL53L5CX_RefreshBaseline_Manual) always
    runs its own learn procedure, independent of this mode. */
#define VL53L5CX_BASELINE_QUICK_WAKE      1
#define VL53L5CX_BASELINE_PRE_SLEEP       2
#define VL53L5CX_BASELINE_NO_REFRESH      3
#define VL53L5CX_DUAL_BASELINE_MODE       1   /* 1 = QUICK_WAKE, 2 = PRE_SLEEP, 3 = NO_REFRESH */

/** ToF grid resolution:
    - 4 = VL53L5CX_RESOLUTION_4X4  (16 zones, faster, lower granularity)
    - 8 = VL53L5CX_RESOLUTION_8X8  (64 zones, slower, higher granularity) */
#define VL53L5CX_DET_RESOLUTION       4

/** Ranging mode for the PRIMARY sensor (raw VL53L5CX ULD driver codes,
    see vl53l5cx_api.h — this ULD implements only these two modes):
    - 1 = CONTINUOUS : integration time is forced to the sensor maximum
      (highest sensitivity); VL53L5CX_DET_INTEGRATION_MS below is ignored
      and the effective frame rate drops below VL53L5CX_DET_RANGING_FREQ_HZ.
    - 3 = AUTONOMOUS (default): the precise integration time from
      VL53L5CX_DET_INTEGRATION_MS is used.
    Applied in VL53L5CX_Configure() (Src/vl53l5cx_detection.c); the startup
    console line "[ToF] Configured: ... mode=..." shows the active value.
    The external guardian sensor always runs in CONTINUOUS mode
    (hardcoded in VL53L5CX_External_Configure()). */
#define VL53L5CX_RANGING_MODE         3

/** Primary sensor integration time (ms) and ranging frequency (Hz).
    Passed to VL53L5CX_Configure() from Src/app_thread.c.
    Driver limit: integration 2..1000 ms (outside the range the call
    fails and the previous value remains).
    Trade-off: longer integration = more signal per zone (better low-light
    / long-range detection) but the requested frequency is only achievable
    while integration + processing < 1/frequency. */
#if VL53L5CX_DET_RESOLUTION == 8
#define VL53L5CX_DET_INTEGRATION_MS   30
#else
#define VL53L5CX_DET_INTEGRATION_MS   45 // 30 auimenta sensibilidad pero da algo de ruido
#endif
#define VL53L5CX_DET_RANGING_FREQ_HZ  15

/** Primary target returned when more than one reflection is present in a
    zone: 1 = CLOSEST, 2 = STRONGEST. A tiny floor insect is closer but can
    reflect less light than the floor, so use CLOSEST for this geometry. */
#define VL53L5CX_DET_TARGET_ORDER      1
#if (VL53L5CX_DET_TARGET_ORDER != 1) && (VL53L5CX_DET_TARGET_ORDER != 2)
#error "VL53L5CX_DET_TARGET_ORDER must be 1 (CLOSEST) or 2 (STRONGEST)"
#endif

/* Resolution-specific baseline samples */
#if VL53L5CX_DET_RESOLUTION == 8
#define VL53L5CX_DET_BASELINE_SAMPLES 60
#else
#define VL53L5CX_DET_BASELINE_SAMPLES 30
#endif
/* Discard live frames before collecting the baseline. The previous code
   collected the baseline first and discarded five frames afterwards, so a
   restart could permanently learn the sensor's warm-up transient. */
#define VL53L5CX_DET_BASELINE_SETTLE_FRAMES  15U

/* Resolution-specific detection thresholds
   (8x8 zones are smaller and noisier, so they need higher thresholds) */
#if VL53L5CX_DET_RESOLUTION == 8
#define VL53L5CX_DET_THRESHOLD_PCT      15      /* 8x8: higher signal drop threshold */
#define VL53L5CX_DET_MOTION_THRESH      200     /* 8x8: higher motion threshold */
#define VL53L5CX_DET_MIN_AFFECTED_ZONES 2       /* 8x8: require 2 zones */
#else
#define VL53L5CX_DET_THRESHOLD_PCT      3       /* previous 6; field trials: 4, then 3 */
#define VL53L5CX_DET_MOTION_THRESH      35      /* previous 60; field trial: 50, then 35 */
#define VL53L5CX_DET_MIN_AFFECTED_ZONES 1       /* 4x4: single zone triggers */
#endif

/* Single-sensor 4x4 local-event detector (HIGH_SENS_TEST/CAMERA only).
   Previous values: absent. A common per-frame distance/signal shift is removed
   before these limits are applied, so coherent trap vibration is not treated
   as a local insect. Strong local distance evidence triggers immediately;
   weak evidence is accumulated while a small insect moves between zones. */
#define VL53L5CX_DET_LOCAL_DIST_STRONG_MM   5U
#define VL53L5CX_DET_LOCAL_DIST_WEAK_MM     3U
#define VL53L5CX_DET_LOCAL_SIGNAL_WEAK_PCT  2U
#define VL53L5CX_DET_LOCAL_TRACK_WINDOW_MS  5000U  /* calibrated for slow tiny-insect travel */
#define VL53L5CX_DET_LOCAL_TRACK_MIN_ZONES  2U
#define VL53L5CX_DET_LOCAL_TRACK_MAX_ZONES  3U  /* 4-zone trial was broad vibration */

/* Optional photo-trigger zone filter for the single-sensor 4x4 high-
   sensitivity detector. Disabled by default: all 16 zones behave exactly as
   in the validated build. When enabled, a set bit allows that zone to request
   a photo. All zones still participate in baseline learning, common-mode
   vibration rejection and environmental/scene adaptation.

   4x4 row-major zone/bit map:
       row 0: zones  0  1  2  3  -> 0x000F
       row 1: zones  4  5  6  7  -> 0x00F0
       row 2: zones  8  9 10 11  -> 0x0F00
       row 3: zones 12 13 14 15  -> 0xF000

   Examples:
       all zones       : 0xFFFFU
       central rows 1+2: 0x0FF0U
       only row 1      : 0x00F0U
       zones 5 and 10  : ((1U << 5) | (1U << 10))

   Confirm the physical orientation with TOFCAL/zone survey before excluding
   zones: sensor rows may not match the displayed camera orientation. */
#define VL53L5CX_DET_TRIGGER_ZONE_FILTER_ENABLED  0
#define VL53L5CX_DET_TRIGGER_ZONE_MASK            0x0FF0U
#if (VL53L5CX_DET_TRIGGER_ZONE_FILTER_ENABLED != 0) && \
    (VL53L5CX_DET_TRIGGER_ZONE_FILTER_ENABLED != 1)
#error "VL53L5CX_DET_TRIGGER_ZONE_FILTER_ENABLED must be 0 or 1"
#endif
#if VL53L5CX_DET_TRIGGER_ZONE_FILTER_ENABLED && \
    ((VL53L5CX_DET_TRIGGER_ZONE_MASK == 0U) || \
     (VL53L5CX_DET_TRIGGER_ZONE_MASK > 0xFFFFU))
#error "VL53L5CX_DET_TRIGGER_ZONE_MASK must select at least one 4x4 zone"
#endif

/* Field logs showed weak spatial tracks firing from unrelated 2% noise in
   several zones. The validated same-zone floor score remains enabled for a
   stationary/slow insect; disable only the legacy cross-zone trigger. */
#define VL53L5CX_DET_WEAK_TRACK_ENABLED     0
/* Fast-edge path for small objects that cross a zone before reaching the
   normal >3% / >=5 mm level thresholds. Both signal and 3-4 mm distance
   evidence require confirmation in the following frame. Previous values:
   absent. */
#define VL53L5CX_DET_FAST_EDGE_SIGNAL_PCT       2U
#define VL53L5CX_DET_FAST_EDGE_DISTANCE_MM      4U
#define VL53L5CX_DET_FAST_BASELINE_SIGNAL_PCT   2U
#define VL53L5CX_DET_FAST_BASELINE_DISTANCE_MM  3U
/* A weak zone may join a spatial track only after recent per-zone movement.
   At 15 Hz, three frames retain about 200 ms of entry evidence. */
#define VL53L5CX_DET_WEAK_MOTION_SIGNAL_PCT     1U
#define VL53L5CX_DET_WEAK_MOTION_DISTANCE_MM    1U
#define VL53L5CX_DET_WEAK_MOTION_MEMORY_FRAMES  3U
/* Slow floor insects may lack a sharp frame edge. Confirm a weak zone across
   two frames when it protrudes toward the opposite-mounted sensor. */
#define VL53L5CX_DET_FLOOR_PROTRUSION_MIN_MM    1U
/* The empty-box survey reached 1 mm or 1% independently, but never sustained
   the combined >=2% signal and >=1 mm toward-sensor residual. Four 15 Hz
   frames admit a tiny insect that remains inside one zone without admitting
   an isolated vibration/noise sample. */
#define VL53L5CX_DET_FLOOR_HOLD_FRAMES           4U
/* A floor insect can produce reliable 2% signal peaks while its millimetre
   distance residual remains inside the noise. Field trials prioritize recall:
   accept the first 2% floor peak, but never lower this to the measured 1%
   empty-box noise floor. A saturated score also survives a blocked interval. */
#define VL53L5CX_DET_FLOOR_SIGNAL_SCORE_HIT       4U
#define VL53L5CX_DET_FLOOR_SIGNAL_SCORE_TRIGGER   12U
/* Sub-threshold MICRO-PERSISTENCE level (calibrated from an empty-box
   TOFCAL trace): empty-box noise is 1-frame 1% / 1-2 mm spikes that hop
   between RANDOM zones, while a small insect that settles into the trap
   holds ~1% / 1-2 mm in the SAME floor zone for seconds. A slow
   same-zone accumulator separates the two without touching any existing
   threshold:
     evidence : floor zone with local_signal >= MICRO_SIGNAL_PCT
                      OR local_distance >= MICRO_DISTANCE_MM
     update   : +MICRO_HIT per evidence frame, -MICRO_DECAY per quiet
                frame (frozen while the LEVEL policy is off, e.g. cooldown)
     trigger  : score reaches MICRO_TRIGGER -> level event, SIGNAL source
   A settled insect (evidence in ~90% of frames) nets ~+1.7/frame and
   fires in ~1.3 s. Random noise (evidence in ~20% of a zone's frames)
   nets ~-0.4/frame and is pinned near 0. The per-frame evidence bit is
   OR-ed into raw_mask, so a present insect is never quietly re-baselined
   (diff/32 drift needs 15 raw-free frames) and its zone latch holds;
   the 12 s stable-plateau recentering remains the self-correction for
   truly static objects (at most one photo). */
#define VL53L5CX_DET_MICRO_PERSIST_ENABLED      1
#define VL53L5CX_DET_MICRO_SIGNAL_PCT           1U
#define VL53L5CX_DET_MICRO_DISTANCE_MM          2U
#define VL53L5CX_DET_MICRO_HIT                  2U
#define VL53L5CX_DET_MICRO_DECAY                1U
#define VL53L5CX_DET_MICRO_TRIGGER              32U
/* Disabled (0): a persistent static bias (field zone 10) re-fired a
   photo every 10 s as long as the bias outlived the interval. If
   re-enabled later, use >= 20000 ms so it outlasts the per-zone
   recentering window. */
#define VL53L5CX_DET_REARM_INTERVAL_MS          0U
/* Weak tracks are restricted to baseline zones within this depth of the
   farthest valid zone (the box floor). Close wall/border zones remain active
   for strong and fast-edge events. Previous value: absent. */
#define VL53L5CX_DET_FLOOR_DEPTH_BAND_MM        30U

/* Single-sensor 4x4 HIGH_SENS_TEST / HIGH_SENS_CAMERA: slow adaptation and
   re-arm. These defaults reproduce the previously hardcoded detector values.
   Count thresholds are FRAMES at the actual sensor rate, not milliseconds. */
#define VL53L5CX_DET_ZONE_CLEAR_FRAMES           3U   /* release latch after raw evidence clears */
#define VL53L5CX_DET_ZONE_QUIET_FRAMES          15U   /* wait before adjusting quiet-zone signal */
#define VL53L5CX_DET_ZONE_QUIET_SIGNAL_PCT       4U
#define VL53L5CX_DET_ZONE_QUIET_DISTANCE_MM      3U
#define VL53L5CX_DET_ZONE_DRIFT_DIVISOR         32U  /* larger = slower quiet-zone signal tracking */
#define VL53L5CX_DET_STABLE_PLATEAU_MS       12000UL /* stationary raw evidence before recentering */
#define VL53L5CX_DET_STABLE_MIN_FRAMES           8U
#define VL53L5CX_DET_STABLE_WINDOW_FRAMES      180U  /* capped by uint8_t counter: <=255 */
#define VL53L5CX_DET_STABLE_MAX_SIGNAL_JITTER_PCT 1U
#define VL53L5CX_DET_STABLE_MAX_DISTANCE_JITTER_MM 1U
#define VL53L5CX_DET_SCENE_SETTLE_MS         5000UL /* coherent scene change before full refresh */
#define VL53L5CX_DET_SCENE_MIN_ZONES           12U  /* 12/15 valid zones in this box */
#define VL53L5CX_DET_SCENE_DISTANCE_MM          4U
#define VL53L5CX_DET_SCENE_SIGNAL_PCT           7U
/* For minutes: e.g. (2UL * 60UL * 1000UL). Raising a settle time makes
   learning slower; raising a quiet-zone threshold can increase false photos. */
#if (VL53L5CX_DET_ZONE_DRIFT_DIVISOR == 0U) || \
    (VL53L5CX_DET_ZONE_CLEAR_FRAMES > 255U) || \
    (VL53L5CX_DET_ZONE_QUIET_FRAMES > 255U) || \
    (VL53L5CX_DET_STABLE_WINDOW_FRAMES > 255U) || \
    (VL53L5CX_DET_STABLE_MIN_FRAMES > VL53L5CX_DET_STABLE_WINDOW_FRAMES)
#error "Invalid ToF zone adaptation configuration"
#endif

/* Previous value: absent. One compact TOFEVT line per accepted capture;
   independent of PERF_DEBUG_LEVEL so production logs expose the trigger. */
#define VL53L5CX_DET_EVENT_TRACE             1

/** Temporary tiny-insect calibration trace. This never requests a capture;
    it only reports the signed local residual used by the detector for every
    valid zone. Keep it enabled while collecting the final calibration logs,
    then set it to 0 for production. */
#define VL53L5CX_DET_CAL_TRACE               0
#define VL53L5CX_DET_CAL_TRACE_INTERVAL_MS   100U

/* Motion indicator tuning — ST plugin level (PRIMARY sensor), applied to
   the SENSOR (via DCI) in VL53L5CX_Configure(). The external guardian
   uses its own VL53L5CX_EXT_MOTION_* defines (EXT block below). The
   plugin runs the motion
   computation inside the sensor's GO2; by default it is programmed to
   monitor movements between 400 mm and 1500 mm. These values match the
   plugin's built-in defaults, so the sensor behavior is unchanged.
   NOTE: they shape the raw per-zone motion values that
   VL53L5CX_DET_MOTION_THRESH is compared against — after changing any of
   them, re-datalog and re-check the ZFRAME motion column.
   See the ToF section of docs/firmware-guide.md at repository root. */
#define VL53L5CX_DET_MOTION_MIN_ZONES       1   /* min_nb_for_global_detection: zones required for the plugin's GLOBAL motion flag (datalog MOTION lines; not part of the firmware trigger) */
#define VL53L5CX_DET_MOTION_PERSIST_FRAMES  10 //  /* nb_of_temporal_accumulations: sensor-side temporal accumulation of the per-zone motion value (higher = smoother, slower reaction) */
#define VL53L5CX_DET_MOTION_EXTRA_NOISE     0   /* extra_noise_sigma: noise margin added to the plugin's estimate (higher = less sensitive) */

/* Minimum signal threshold:
   Zones with signal below this are skipped during baseline learning
   and detection. Prevents false triggers from noisy/blind zones. */
#define VL53L5CX_DET_MIN_SIGNAL 500

/* In single-sensor 4x4 high-sensitivity camera mode, periodic and adaptive
   baseline refreshes both run. The periodic timer starts at the completion
   of every full baseline, including the adaptive three-photo refresh. It
   expires after PERIODIC_CAMERA_INTERVAL_MS (~67 s by default),
   even if a zone is latched or blocked. This can learn an insect or ongoing
   vibration as background; a later refresh can restore the quiet baseline
   when the scene settles. Each refresh interrupts ranging for the settle
   frames and baseline samples. Other modes retain the existing frame-based
   counter and its quiet gate. Set the camera interval to e.g.
   (5UL * 60UL * 1000UL) for 5 minutes; do not edit the legacy frame count
   to tune this mode. Keep the interval below 2^32 ms (about 49 days). */
#define VL53L5CX_DET_PERIODIC_RESTART_ENABLED   1
#define VL53L5CX_DET_PERIODIC_RESTART_INTERVAL  1000 /* N frames: other modes and default below */
// time between baselines and refresh periodic!!! time between automatic baselines!!!!!!
//#define VL53L5CX_DET_PERIODIC_CAMERA_INTERVAL_MS \
    ((1000UL * VL53L5CX_DET_PERIODIC_RESTART_INTERVAL) / VL53L5CX_DET_RANGING_FREQ_HZ)

#define VL53L5CX_DET_PERIODIC_CAMERA_INTERVAL_MS (5UL * 60UL * 1000UL) // 2 min time for the autmatic refresh

    #if VL53L5CX_DET_PERIODIC_RESTART_ENABLED && \
    (VL53L5CX_DET_PERIODIC_CAMERA_INTERVAL_MS == 0UL)
#error "Periodic ToF camera interval must be greater than zero"
#endif

/* MODE 2: Consecutive camera activation refresh. The generic values remain
   unchanged for dual-sensor and legacy detector modes. */

#define VL53L5CX_DET_ADAPTIVE_REFRESH_ENABLED   1

// this two are for the 8x8 mode
#define VL53L5CX_DET_REFRESH_WINDOW_SECS        5    /* seconds after the previous capture pipeline */
#define VL53L5CX_DET_MAX_DETECTIONS             1    /* camera activations before refresh */

/* HIGH_SENS_CAMERA 4x4 override. Previous behavior: absent because this mode
   bypassed the activation counter. Field logs showed recurring weak 2% tracks;
   three activations inside this rolling window now force one full baseline. */

//This is more relevant for the 4x4 functions that it is what is working now!

#define VL53L5CX_DET_HIGH_SENS_REFRESH_WINDOW_SECS  30
#define VL53L5CX_DET_HIGH_SENS_MAX_DETECTIONS       1
/* Previous values: 60, then 10. The corrected baseline now settles before
   learning; keep only a short recovery interval and reject fast-only
   transients while normal level/track evidence remains active. */

// time after the refresh to avoid enter in bucle of multiple refrehs activation refresh activation
#define VL53L5CX_DET_HIGH_SENS_REARM_HOLDOFF_SECS    3


// similar to the previous one also we avoid the 5 consecutive frames of ToF just to wait for stabilization
/* Fresh frames skipped for photo requests after camera/SD returns or a
   stable-scene baseline completes; detector/latches still update per frame. */
#define VL53L5CX_DET_HIGH_SENS_CAPTURE_COOLDOWN_FRAMES 5U

/* UART1 debug output
   DEBUG MODE 1: ZFRAME   - compact per-zone data every N frames (zone_monitor.py)
   DEBUG MODE 2: ALLPARAM - full per-zone parameters every N frames (datalogger.py)
   Both can be enabled simultaneously (bandwidth trade-off). */
/* 4x4 TEST_TOF_MODE floor/wall survey: one snapshot every 2 s (including
   candidate frames), plus accepted triggers and drift refreshes.
   0 disables periodic snapshots; event snapshots still print.
   Previous value: no dedicated zone snapshot log. */
#define VL53L5CX_DET_ZONE_LOG_INTERVAL_MS  2000U
/* Previous ZFRAME value: 1 (every frame for zone_monitor.py). Suppress it
   only while the temporary ToF-only zone survey is active. */
#if TEST_TOF_MODE && VL53L5CX_DET_ZONE_SURVEY
#define VL53L5CX_DET_DEBUG_ZFRAME       0
#else
#define VL53L5CX_DET_DEBUG_ZFRAME       0  //1 for debug and python interface
#endif
#define VL53L5CX_DET_DEBUG_ZFRAME_INT   0  //1 for debug and python interface  /* emit ZFRAME every N Update() frames */
#define VL53L5CX_DET_DEBUG_ALLPARAMS    0
#define VL53L5CX_DET_DEBUG_ALLPARAM_INT 5   /* emit ALLPARAM every N Update() frames */

/* ================================================================
   EXT (GUARDIAN) SENSOR — INDEPENDENT CONFIGURATION
   ================================================================
   Active only in dual mode (VL53L5CX_DUAL_SENSOR = 1). The external
   (guardian) VL53L5CX @ 0x62 used to share the VL53L5CX_DET_* defines
   above with the primary and had its timing hardcoded in
   VL53L5CX_External_Configure(). It is now fully independent: every
   value below can be tuned separately.

   Each default equals the value the guardian used before this block
   existed, so an untouched block keeps the previous behavior exactly.

   Where applied (Src/vl53l5cx_detection.c):
     - timing + motion plugin  : VL53L5CX_External_Configure()
       (console: "[EXT] Configured: ..." and "[EXT] Detection: ...")
     - thresholds + min signal : VL53L5CX_External_Update() and
       VL53L5CX_External_LearnBaseline()

   Still SHARED / not independent:
     - grid resolution (VL53L5CX_DET_RESOLUTION sizes the zone arrays
       and the ZFRAME / EXT,ZFRAME frames of both sensors),
     - guardian target order (CLOSEST) and sharpener (10 %), hardcoded,
     - baseline-refresh policy (PERIODIC/ADAPTIVE flags are common;
       the guardian keeps its own counters). */
#if VL53L5CX_DUAL_SENSOR

/** External sensor detection confirmation frames.
    Number of consecutive detection frames required from the external sensor
    before waking the camera ToF. Prevents false triggers from momentary noise. */
#define VL53L5CX_DUAL_CONFIRM_FRAMES      2

/** Secondary sensor baseline samples (can be fewer for faster init). */
#define VL53L5CX_EXT_BASELINE_SAMPLES 30

/* ---- timing / ranging configuration (was hardcoded: 30 ms / 15 Hz /
   CONTINUOUS) ---- */
/** EXT integration time (ms), driver limit 2..1000. Ignored in
    CONTINUOUS mode (integration forced to the sensor maximum). */
#define VL53L5CX_EXT_INTEGRATION_MS       30

/** EXT ranging frequency (Hz). The effective rate is limited by the
    integration time (integration + processing < 1/frequency). */
#define VL53L5CX_EXT_RANGING_FREQ_HZ      15

/** EXT ranging mode — raw VL53L5CX ULD driver code, same values as
    VL53L5CX_RANGING_MODE:
      1 = CONTINUOUS : integration forced to the sensor maximum.
      3 = AUTONOMOUS : VL53L5CX_EXT_INTEGRATION_MS used precisely. */
#define VL53L5CX_EXT_RANGING_MODE         1

/* ---- detection thresholds (guardian trigger -> wakes the primary)
   Resolution-dependent defaults mirror the shared DET defines above,
   so an untouched block keeps the previous (shared) behavior. ---- */
#if VL53L5CX_DET_RESOLUTION == 8
#define VL53L5CX_EXT_THRESHOLD_PCT        15    /* signal drop % strictly greater than baseline */
#define VL53L5CX_EXT_MOTION_THRESH        200   /* per-zone motion value >= this */
#define VL53L5CX_EXT_MIN_AFFECTED_ZONES   2     /* zones needed for a frame trigger */
#else
#define VL53L5CX_EXT_THRESHOLD_PCT        6     /* signal drop % strictly greater than baseline */
#define VL53L5CX_EXT_MOTION_THRESH        60    /* per-zone motion value >= this */
#define VL53L5CX_EXT_MIN_AFFECTED_ZONES   1     /* zones needed for a frame trigger */
#endif

/** EXT minimum signal (kcps/spad): zones below this are skipped during
    baseline learning AND detection (was the shared
    VL53L5CX_DET_MIN_SIGNAL). */
#define VL53L5CX_EXT_MIN_SIGNAL           500

/* ---- EXT ST motion indicator plugin (applied to the guardian via DCI
    in VL53L5CX_External_Configure(); shapes the raw per-zone motion
    values compared against VL53L5CX_EXT_MOTION_THRESH. After changing
    any of them, re-check the EXT,ZFRAME motion column.) ---- */
#define VL53L5CX_EXT_MOTION_MIN_ZONES        1  /* min_nb_for_global_detection (was shared VL53L5CX_DET_MOTION_MIN_ZONES) */
#define VL53L5CX_EXT_MOTION_PERSIST_FRAMES  16  /* nb_of_temporal_accumulations (was shared VL53L5CX_DET_MOTION_PERSIST_FRAMES) */
#define VL53L5CX_EXT_MOTION_EXTRA_NOISE      0  /* extra_noise_sigma (was shared VL53L5CX_DET_MOTION_EXTRA_NOISE) */

#endif /* VL53L5CX_DUAL_SENSOR */

#endif /* APP_CONFIG */

