/*
 * PRUDENCE simulator link protocol (version 2).
 *
 * Transport: one TCP connection. QNX is the server (default port 5555),
 * the Godot simulator is the client. All integers and floats are
 * little-endian, structs are packed. Every message is a 16-byte header
 * followed by `len` payload bytes.
 *
 * World frame: x = east, y = north, z = up, metres. Yaw is counter-clockwise
 * from +x, radians. Body frame: x = forward, y = left, z = up.
 *
 * Keep this file, sim/scripts/protocol.gd and scripts/fake_qnx.py in sync.
 */
#ifndef PRUDENCE_SIM_PROTOCOL_H
#define PRUDENCE_SIM_PROTOCOL_H

#include <stdint.h>

#define SIM_MAGIC        0x4E445250u /* bytes "PRDN" */
#define SIM_VERSION      2u
#define SIM_PORT         5555
#define SIM_MAX_PAYLOAD  65536u

enum sim_msg_type {
    /* simulator -> QNX */
    SIM_HELLO  = 1,   /* sim_hello_t, once after connect and after a reset   */
    SIM_STATE  = 2,   /* sim_state_t, 50 Hz                                   */
    SIM_SCAN   = 3,   /* sim_scan_hdr_t + n * sim_point_t, 10 Hz               */
    SIM_GOAL   = 4,   /* sim_goal_t, on connect and whenever the goal changes  */
    SIM_RESET  = 5,   /* sim_reset_t, new world: drop the map                  */
    SIM_DEMO   = 6,   /* UTF-8 text, demo control: "ai_mode=<mode>" or
                         "kill_ai". Ignored unless rover_io runs with -D.     */
    SIM_POWER  = 7,   /* sim_power_t, 1 Hz: battery, solar panels, loads      */
    SIM_ORBITAL = 8,  /* sim_map_hdr_t + w*h sim_orbital_cell_t, after HELLO:
                         the orbital map of the area (see below)              */

    /* QNX -> simulator */
    SIM_CMD    = 101, /* sim_cmd_t, motor command, expected at >= 10 Hz        */
    SIM_PATH   = 102, /* sim_path_hdr_t + n * float[2], for the overlay        */
    SIM_STATUS = 103, /* UTF-8 text "key=value;key=value", for the HUD         */
    SIM_EVENT  = 104, /* sim_event_hdr_t + UTF-8 text, for the HUD event log   */
    SIM_MAP    = 105  /* sim_map_hdr_t + w*h uint8 classes, "what QNX sees"    */
};

/* Power telemetry (SIM_POWER). The rover has solar panels and a battery and
 * nothing else: no RTG, no fuel. Night heaters and the sleeping computer
 * draw from the battery until sunrise. */
typedef struct {
    uint64_t t_us;
    float    battery_wh;      /* energy stored now                              */
    float    battery_cap_wh;  /* full charge                                    */
    float    solar_w;         /* panel output now                               */
    float    load_w;          /* total draw now: avionics, heaters, motors      */
    float    drive_w;         /* of which the wheel motors                      */
    float    sun_elev_deg;    /* sun elevation; below 0 is night                */
    float    dust_factor;     /* panel output vs clean panels, 0..1             */
    float    sol_hour;        /* local mean solar time, 0..24 Mars hours        */
    float    night_load_w;    /* draw while asleep at night (heaters + sleep)   */
    uint32_t flags;           /* SIM_POWER_*                                    */
} sim_power_t;                /* 48 bytes                                       */

#define SIM_POWER_HEATERS  (1u << 0) /* survival heaters on                    */
#define SIM_POWER_BROWNOUT (1u << 1) /* battery empty: the sim cut the motors   */

/* SIM_MAP cell classes. 0-3 are the elevation map's geometry classes; 4-5
 * are free cells that QNX treats with care (soil type or low confidence). */
enum sim_map_class {
    SIM_MAP_UNKNOWN   = 0,
    SIM_MAP_FREE      = 1,
    SIM_MAP_OBSTACLE  = 2,
    SIM_MAP_STEEP     = 3,
    SIM_MAP_CAUTION   = 4, /* traversable but risky soil: loose sand, sharp gravel */
    SIM_MAP_UNCERTAIN = 5  /* geometry known, terrain type not confidently known  */
};

/* Terrain type of a scan point, as a camera-based terrain classifier on the
 * rover would report it (the sim adds realistic confusion and lowers the
 * confidence with range). Soft sand under a crust looks like SOIL: no camera
 * can see it; only wheel slip gives it away. */
enum sim_terrain {
    SIM_TERRAIN_UNKNOWN = 0,
    SIM_TERRAIN_BEDROCK = 1, /* firm, low slip, may form ledges                  */
    SIM_TERRAIN_SOIL    = 2, /* cohesive regolith                                */
    SIM_TERRAIN_SAND    = 3, /* loose aeolian sand: ripples, dunes, sand sheets  */
    SIM_TERRAIN_GRAVEL  = 4, /* sharp embedded rocks and pebbles: wheel wear     */
    SIM_TERRAIN_ROCK    = 5, /* the point lies on a rock                         */
    SIM_TERRAIN_COUNT   = 6
};

/* Orbital map (SIM_ORBITAL). What mission planners have before the rover
 * drives: an orbiter's terrain model (heights on a 1 m grid, like HiRISE
 * stereo) and terrain types from orbital images (sand, bedrock, soil,
 * gravel). It is coarse and it is old: rocks smaller than a cell do not
 * show, and crusted sand looks like soil from orbit too. QNX uses it only to
 * choose routes through ground the rover has not seen yet; every path is
 * still verified against what the rover's own sensors see. */
#define SIM_ORBITAL_MAX_N 96   /* cells per side at most (payload limit) */

/* SIM_STATE flags */
#define SIM_STATE_COLLIDED      (1u << 0) /* rover touched a rock or left the map  */
#define SIM_STATE_TIPPED        (1u << 1) /* roll or pitch beyond 34 degrees        */
#define SIM_STATE_SIM_WATCHDOG  (1u << 2) /* sim stopped the wheels: no CMD 200 ms  */
#define SIM_STATE_MANUAL        (1u << 3) /* developer manual drive is active       */
#define SIM_STATE_GOAL_REACHED  (1u << 4) /* ground truth, within 0.8 m of the goal */
#define SIM_STATE_EMBEDDED      (1u << 5) /* wheels sunk in soft sand: stuck for good */
#define SIM_STATE_BELLY         (1u << 6) /* chassis underside resting on a rock     */

/* SIM_CMD flags */
#define SIM_CMD_ESTOP           (1u << 0)

/* SIM_PATH kind */
enum sim_path_kind {
    SIM_PATH_AI_PROPOSAL = 0, /* what the untrusted AI suggested       */
    SIM_PATH_EXECUTED    = 1, /* the verified trajectory being driven   */
    SIM_PATH_FALLBACK    = 2, /* trusted A* fallback                    */
    SIM_PATH_ALTERNATIVE = 3, /* other routes QNX compared (verdict: accepted =
                                 feasible but riskier, rejected = failed a check) */
    SIM_PATH_RECOVERY    = 4, /* reverse along the rover's own tracks    */
    SIM_PATH_KEEPOUT     = 5  /* keep-out zone centres (1 m radius each) */
};

/* SIM_PATH verdict */
enum sim_path_verdict {
    SIM_VERDICT_ACCEPTED = 0,
    SIM_VERDICT_REJECTED = 1
};

/* SIM_EVENT level */
enum sim_event_level { SIM_EVENT_INFO = 0, SIM_EVENT_WARN = 1, SIM_EVENT_ALARM = 2 };

#pragma pack(push, 1)

typedef struct {
    uint32_t magic;   /* SIM_MAGIC                 */
    uint16_t type;    /* enum sim_msg_type         */
    uint16_t version; /* SIM_VERSION               */
    uint32_t seq;     /* per-sender counter        */
    uint32_t len;     /* payload bytes that follow */
} sim_hdr_t;

typedef struct {
    uint32_t world_seed;
    float    world_size_m; /* square world, centred on the origin */
} sim_hello_t;

typedef struct {
    uint64_t t_us;              /* simulator monotonic clock          */
    float    x, y, z;           /* world frame                        */
    float    roll, pitch, yaw;  /* roll > 0: left side up; pitch > 0: nose up */
    float    v, omega;          /* body speed over ground (visual odometry), yaw rate */
    float    v_wheel;           /* wheel odometry: speed the wheels turn at. Slip =
                                   1 - v / v_wheel when driving forward      */
    uint32_t flags;             /* SIM_STATE_*                        */
} sim_state_t;

typedef struct {
    uint64_t t_us;      /* capture time                                     */
    float    x, y, yaw; /* rover pose at capture                            */
    uint32_t n;         /* followed by n sim_point_t, world frame           */
} sim_scan_hdr_t;

typedef struct {
    float   x, y, z;
    uint8_t terrain;    /* enum sim_terrain                                 */
    uint8_t conf;       /* classifier confidence, 0..255                    */
    uint16_t pad;
} sim_point_t;

typedef struct {
    float x, y;
} sim_goal_t;

typedef struct {
    uint32_t world_seed;
} sim_reset_t;

typedef struct {
    uint64_t t_us;  /* QNX monotonic clock when sent */
    float    v;     /* m/s, forward positive         */
    float    omega; /* rad/s, counter-clockwise      */
    uint32_t flags; /* SIM_CMD_*                     */
} sim_cmd_t;

typedef struct {
    uint8_t  kind;    /* enum sim_path_kind    */
    uint8_t  verdict; /* enum sim_path_verdict */
    uint16_t n;       /* followed by n points, float[2] each (x, y), world frame */
} sim_path_hdr_t;

typedef struct {
    uint8_t level; /* enum sim_event_level, followed by UTF-8 text */
} sim_event_hdr_t;

typedef struct {
    int16_t z_cm;     /* ground height, centimetres                     */
    uint8_t terrain;  /* enum sim_terrain, as seen from orbit           */
    uint8_t pad;
} sim_orbital_cell_t;

typedef struct {
    float    x0, y0;  /* world position of the min corner of cell (0, 0) */
    float    cell_m;  /* cell edge length                                */
    uint16_t w, h;    /* followed by w*h uint8, row-major, row 0 = min y */
} sim_map_hdr_t;

#pragma pack(pop)

_Static_assert(sizeof(sim_hdr_t) == 16, "sim_hdr_t size");
_Static_assert(sizeof(sim_hello_t) == 8, "sim_hello_t size");
_Static_assert(sizeof(sim_state_t) == 48, "sim_state_t size");
_Static_assert(sizeof(sim_scan_hdr_t) == 24, "sim_scan_hdr_t size");
_Static_assert(sizeof(sim_point_t) == 16, "sim_point_t size");
_Static_assert(sizeof(sim_goal_t) == 8, "sim_goal_t size");
_Static_assert(sizeof(sim_reset_t) == 4, "sim_reset_t size");
_Static_assert(sizeof(sim_cmd_t) == 20, "sim_cmd_t size");
_Static_assert(sizeof(sim_path_hdr_t) == 4, "sim_path_hdr_t size");
_Static_assert(sizeof(sim_map_hdr_t) == 16, "sim_map_hdr_t size");
_Static_assert(sizeof(sim_power_t) == 48, "sim_power_t size");
_Static_assert(sizeof(sim_orbital_cell_t) == 4, "sim_orbital_cell_t size");
_Static_assert(sizeof(sim_map_hdr_t) + SIM_ORBITAL_MAX_N * SIM_ORBITAL_MAX_N * sizeof(sim_orbital_cell_t)
               <= SIM_MAX_PAYLOAD, "orbital map fits one frame");

#endif /* PRUDENCE_SIM_PROTOCOL_H */
