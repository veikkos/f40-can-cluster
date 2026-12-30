#pragma once

enum INDICATOR {
    I_OFF = 0,
    I_LEFT,
    I_RIGHT,
    I_HAZZARD
};

// 0x21A byte 0
enum CAN_LIGHTS {
    L_HIGH_BEAM = 0x02,
    L_SIDE_LIGHT = 0x04, // The low beam symbol is in 0x224
    L_FRONT_FOG = 0x20,
    L_REAR_FOG = 0x40
};

enum GEAR {
    PARK = -1,
    REVERSE = 0,
    NEUTRAL = 1,
    DRIVE = 2
};

enum GEAR_MANUAL {
    NONE = 0, M1, M2, M3, M4, M5, M6, M7, M8
};

enum GEAR_MODE {
    NORMAL,
    SPORT
};

enum DRIVE_MODE {
    DM_UNKNOWN = 0,
    DM_COMFORT,
    DM_SPORT,
    DM_SPORT_PLUS,
    DM_ECO_PRO
};

enum IGNITION_STATE {
    IG_OFF = 0,
    IG_ACCESSORY = 1,
    IG_ON = 2,
    IG_STARTER = 3
};

// 0x105 byte 2, collision warning picture
enum COLLISION_PICTURE : uint8_t {
    CP_NONE = 0x00,
    CP_PEDESTRIAN = 0x01,                 // 0x02 looks the same
    CP_PEDESTRIAN_FROM_LEFT = 0x03,
    CP_PEDESTRIAN_WALKING_LEFT = 0x04,
    CP_PEDESTRIANS_WALKING_RIGHT = 0x05,  // One standing, one walking
    CP_PEDESTRIANS_WALKING_LEFT = 0x06,   // One standing, one walking
    CP_PEDESTRIANS_WALKING_BOTH = 0x07,   // One walking left, one right
    CP_PEDESTRIANS_THREE = 0x08,          // One standing, one walking left, one right
    CP_DEER_RIGHT = 0x09,
    CP_DEER_LEFT = 0x0A,
    CP_CAR = 0x0B,
    CP_WARNING_TRIANGLE = 0x0C,
    CP_CAR_RIGHT = 0x0D,
    CP_CAR_LEFT = 0x0E,
    CP_GIVE_WAY = 0x0F,
    CP_STOP = 0x10,
    CP_RED_LIGHT = 0x11,
    CP_STOP_STEADY = 0x30                 // Does not blink
};

// 0x105 byte 3, collision warning level
enum COLLISION_LEVEL : uint8_t {
    CL_NONE = 0x00,
    CL_WARNING = 0x01,  // Steady
    CL_URGENT = 0x02    // Blinking
};

enum ErrorLightID : uint16_t {
    BOOT_OPEN = 19,
    CHECK_ENGINE = 34,
    YELLOW_TRIANGLE = 37,
    OVERHEAT_RED = 39,
    RED_TRIANGLE = 41,
    LIMIT_RED = 62,
    LIMIT_YELLOW = 78,
    DTC_MODE = 184,
    LOW_TIRE_PRESSURE_FRONT_LEFT = 139,
    LOW_TIRE_PRESSURE_REAR_RIGHT = 140,
    LOW_TIRE_PRESSURE_REAR_LEFT = 141,
    LOW_TIRE_PRESSURE_FRONT_RIGHT = 143,
    LOW_TIRE_PRESSURE_ALL = 147,
    DSC_TRIANGLE_DOUBLE = 36,
    DSC_TRIANGLE_SYMBOL_ONLY = 215,
    OIL_RED = 212,
    BATTERY_RED = 213,
    OVERHEAT_YELLOW = 257,
    SERVICE_LIGHT = 281,
    RESTRAINT_SYSTEM = 97,
    STEERING_SYSTEM = 627,
    GEARBOX_TEMP_YELLOW = 104,
    COOLANT_LOW = 166,
    DOOR_OPEN_FRONT_RIGHT = 14,
    DOOR_OPEN_FRONT_LEFT = 15,
    DOOR_OPEN_REAR_LEFT = 16,
    DOOR_OPEN_REAR_RIGHT = 17,
    BONNET_OPEN = 18,
    TRANSMISSION_DRIVE_MODERATELY = 173,
    HIGH_BRAKE_LOAD = 431,
    ALARM_LIGHT = 508,
    CHECKERED_FLAG = 446
};

struct FuelLevelPoint {
    float fuel_percent;  // 1.0 = 100%, 0.75 = 75%, etc.
    uint16_t meter_level; // Value to send to the cluster
};

struct STimers {
    uint32_t lastTime = 0;
    uint32_t lastTaskTime = 0;
    uint16_t canCounter = 0;
};

struct SInput {
    IGNITION_STATE ignition = IG_ON;
    INDICATOR indicator_state = I_OFF;

    bool time_valid = false; // Set when the PC has sent a time
    uint16_t time_year = 2010;
    uint8_t time_month = 1;
    uint8_t time_day = 1;
    uint8_t time_hour = 12;
    uint8_t time_minute = 0;
    uint8_t time_second = 0;

    uint16_t rpm = 0;
    uint16_t speed = 0;
    bool show_mph = false; // Second speed readout in mph
    bool center_view = false; // M coding, gear and speed between the dials
    GEAR currentGear = PARK;
    GEAR_MANUAL explicitGear = NONE;
    GEAR_MODE mode = NORMAL;
    uint16_t fuel = 1000;
    uint16_t fuel_injection = 0;
    uint8_t water_temp = 0;
    uint8_t oil_temp = 0;
    uint16_t custom_light = 0;

    bool custom_light_on = false;
    bool light_shift = false;
    bool light_highbeam = false;
    bool light_lowbeam = true;
    bool light_fog = false;
    bool light_tc_active = false;
    bool light_esc_active = false;
    bool light_tc_disabled = false;
    bool light_esc_disabled = false;
    bool light_beacon = false;
    bool oil_warn = false;
    bool battery_warn = false;
    bool engine_temp_yellow = false;
    bool engine_temp_red = false;
    bool check_engine = false;
    bool clutch_temp = false;
    bool brake_temp = false;
    bool radiator_warn = false;
    bool engine_running = true;
    int16_t power = 0; // % * 10, negative = charging
    bool yellow_triangle = false;
    bool red_triangle = false;
    bool gear_issue = false;
    bool checkered_flag = false;
    bool limit_yellow = false;
    bool limit_red = false;

    struct {
        bool fl_deflated = false;
        bool fr_deflated = false;
        bool rl_deflated = false;
        bool rr_deflated = false;
        bool all_deflated = false;
    } tires;

    struct {
        bool fl_open = false;
        bool fr_open = false;
        bool rl_open = false;
        bool rr_open = false;
        bool tailgate_open = false;
        bool bonnet_open = false;
    } doors;

    bool handbrake = false;

    // bc_pressed stays set until the press has been sent
    bool bc_button = false;
    bool bc_pressed = false;


    DRIVE_MODE drive_mode = DM_UNKNOWN;

    struct {
        bool enabled = false;
        uint16_t speed = 0;

        struct {
            uint8_t distance = 0; // 0: no ACC, 1-4: distances from short to far
            bool yellow_car_static = false;
            bool red_car_blinking = false;
        } acc;
    } cruise;

    uint16_t speed_limit = 0; // Traffic sign, km/h in steps of 5. 0: no sign
    uint16_t max_rpm = 0; // Start of the redline in steps of 50. 0: unknown

    bool high_beam_assist = false; // High beam assistant active
    bool lane_line_left = false;   // Lane camera sees a line on the left of the car
    bool lane_line_right = false;  // and on the right
    bool lane_camera = false;      // Lane camera available
    bool lane_warning_left = false;  // Drifting over the line on the left
    bool lane_warning_right = false; // and on the right
};
