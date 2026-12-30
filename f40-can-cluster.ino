#include "config.h"
#include <Arduino.h>
#include "types.h"
#include "serial.h"
#include "pc_printf.h"
#include "can_adapter.h"

/*
    BMW F40 fully digital instrument cluster on CAN. See config.h for options.

    Based on f02-can-cluster. Comments about what the cluster does or what was seen on the bench
    are about the F02 cluster unless they mention the F40.

    Many frames carry a CRC and an alive counter:
      byte 0  CRC8 (polynomial 0x1D, init 0xFF) over the rest of the frame, XOR a constant per ID
      byte 1  low nibble is an alive counter 0..14
*/

STimers s_timers;
SInput s_input;

static uint8_t crc8(const uint8_t* data, uint8_t len, uint8_t xor_out) {
    uint8_t crc = 0xFF;
    for (uint8_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (uint8_t b = 0; b < 8; ++b) {
            crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x1D) : (uint8_t)(crc << 1);
        }
    }
    return crc ^ xor_out;
}

static void canSendCrc(uint32_t id, uint8_t* frame, uint8_t len, uint8_t xor_out) {
    frame[0] = crc8(&frame[1], len - 1, xor_out);
    canSend(id, frame, len);
}

static inline uint8_t nextCounter(uint8_t& counter) {
    uint8_t value = counter;
    counter = (counter + 1) % 15;
    return value;
}

bool canSendIgnitionFrame() {
    static uint8_t counter = 0;

    // Terminal state: 0x06 KL30B (display off), 0x08 KL R, 0x8A KL15
    uint8_t state;
    switch (s_input.ignition) {
        case IG_ACCESSORY: state = 0x08; break;
        case IG_ON:
        case IG_STARTER:   state = 0x8A; break;
        case IG_OFF:
        default:           state = 0x06; break;
    }

    uint8_t frame[8] = {0, (uint8_t)(0x80 | nextCounter(counter)), state, 0xDD, 0xF1, 0x01, 0x30, 0x06};
    canSendCrc(0x12F, frame, sizeof(frame), 0x44);
    return true;
}

// Vehicle state. Part of the set that turned the display on, not known if it is needed.
bool canSendVehicleStatus() {
    static uint8_t counter = 0;

    bool on = s_input.ignition != IG_OFF;
    uint8_t frame[8] = {0, 0, 0x00, 0x00, 0x00, 0x00, 0xE3, 0xFF};
    if (on) {
        frame[2] = 0x02;
        frame[3] = 0x12;
        frame[4] = 0x01;
        frame[6] = 0x2A;
    }
    frame[1] = (uint8_t)((on ? 0xA0 : 0x00) | nextCounter(counter));
    canSendCrc(0x03C, frame, sizeof(frame), 0x91);
    return true;
}

// Network management frame of the gateway. Keeps the cluster awake. Its own message is 0x560: 40 60 00..,
// so byte 0 is 0x40, byte 1 the node address and the rest probably the functions to keep awake, here all of them.
// Once asleep the cluster has only woken up from a power cycle.
bool canSendNetworkManagement() {
    uint8_t frame[8] = {0x40, 0x10, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    canSend(0x510, frame, sizeof(frame));
    return true;
}

// RPM in 10 rpm steps. Byte 4 lights the EfficientDynamics energy recovery
// (from fatihcesur/bmw-f30-cluster-simhub).
bool canSendRPM() {
    static uint8_t counter = 0;

    uint16_t rpm_raw = s_input.rpm / 10;
    if (rpm_raw > 0xFFF) rpm_raw = 0xFFF;

    uint8_t frame[8] = {
        0,
        (uint8_t)(((rpm_raw & 0x0F) << 4) | nextCounter(counter)),
        (uint8_t)(rpm_raw >> 4),
        0xC0,
        (uint8_t)(s_input.power < 0 ? 0xF6 : 0xF0),
        0x44, // 0xFF is an invalid signal on the F40
        0xFF, 0xFF
    };
    canSendCrc(0x0F3, frame, sizeof(frame), 0x7A);
    return true;
}

// Accelerator pedal. In ECO PRO a changing value shows the "ease off the pedal" tip,
// so it could be fed from the game's throttle.
bool canSendAcceleratorPedal() {
    static uint8_t counter = 0;
    // 0xC0 is the value in the F11 frame the payload comes from. The cluster takes any
    // value 0x00-0xFF, the scale is not known.
    uint8_t accelerator_pedal = 0xC0;

    uint8_t frame[8] = {
        0,
        (uint8_t)(0x10 | nextCounter(counter)),
        0x00, 0x10, 0x00, 0xE0, 0x7F,
        accelerator_pedal
    };
    canSendCrc(0x0D9, frame, sizeof(frame), 0x22);
    return true;
}

bool canSendSpeed() {
    static uint8_t counter = 0;

    // The cluster shows 10 %, at most 1 km/h, more than it gets
    uint32_t speed = s_input.speed; // km/h * 10
    speed = speed <= 110 ? speed * 10 / 11 : speed - 10;
    uint32_t raw = speed * 64 / 10;
    if (raw > 0xFEFF) raw = 0xFEFF;

    // Direction: 0x81 stationary, 0x91 forward, 0xA1 reverse
    uint8_t state = 0x81;
    if (raw > 0) {
        state = s_input.currentGear == REVERSE ? 0xA1 : 0x91;
    }

    uint8_t frame[5] = {
        0,
        (uint8_t)(0xC0 | nextCounter(counter)),
        (uint8_t)(raw & 0xFF), (uint8_t)(raw >> 8),
        state
    };
    canSendCrc(0x1A1, frame, sizeof(frame), 0xA9);
    return true;
}

bool canSendGearboxData() {
    static uint8_t counter = 0;

    // Bits 5-7 position, bit 3 gear number blinks, bits 0-2 program
    const uint8_t PROGRAM_MANUAL = 2;
#ifdef M_CODING
    const uint8_t PROGRAM_SPORT = 3; // Big gear number with a small D. 1 shows nothing in the M layout.
#else
    const uint8_t PROGRAM_SPORT = 1;
#endif

    uint8_t position = 0x00;
    switch (s_input.currentGear) {
        case PARK:    position = 0x20; break;
        case REVERSE: position = 0x40; break;
        case NEUTRAL: position = 0x60; break;
        case DRIVE:   position = 0x80; break;
    }

    const bool driving = s_input.currentGear == DRIVE;
    const bool sport_automatic = driving && s_input.mode == SPORT;
    const bool manual = driving && !sport_automatic && s_input.explicitGear != NONE;
    const bool gear_blinking = false;

    // The normal automatic shows only D
    uint8_t gear_number = 0;
    if (sport_automatic) position |= PROGRAM_SPORT;
    if (manual) position |= PROGRAM_MANUAL;
    if (gear_blinking) position |= 0x08;
    if (sport_automatic || manual) gear_number = s_input.explicitGear;

#ifdef M_CODING
    // Drivelogic shift speed, 1-3 bars next to the gear. 0 hides them. The game has no such setting,
    // so it follows the drive mode, like the M1 and M2 shown with it.
    uint8_t drivelogic = 0;
    if (driving) {
        switch (s_input.drive_mode) {
            case DM_COMFORT:
            case DM_ECO_PRO:    drivelogic = 1; break;
            case DM_SPORT:      drivelogic = 2; break;
            case DM_SPORT_PLUS: drivelogic = 3; break;
            default:            break;
        }
    }
    const uint8_t shift_speed = 0xF0 | drivelogic;
#else
    const uint8_t shift_speed = 0xFF;
#endif

    uint8_t frame[5] = {
        0,
        (uint8_t)((gear_number << 4) | nextCounter(counter)),
        position, 0xFC, shift_speed
    };
    canSendCrc(0x3FD, frame, sizeof(frame), 0xD6);
    return true;
}

bool canSendEngineTemperatures() {
    static uint8_t counter = 0;
#ifdef M_CODING
    const uint16_t max_rpm = 7200;
#else
    const uint16_t max_rpm = 6850;
#endif

    uint8_t frame[8] = {
        0,
        (uint8_t)(0x10 | nextCounter(counter)),
        0x82, 0x4E,
        (uint8_t)min(s_input.water_temp + 48, 0xFE),
        (uint8_t)min(s_input.oil_temp + 48, 0xFE),
        0x05,
        (uint8_t)(max_rpm / 50)
    };
    canSendCrc(0x3F9, frame, sizeof(frame), 0xF1);
    return true;
}

#ifdef M_CODING
// Start of the redline in percent of the warm one: 70 up to 40 C oil, 100 from 80 C, linear between
static uint8_t redlinePercent(uint8_t oil_temp) {
    if (oil_temp == 0) return 100;  // No oil temperature
    if (oil_temp > 200) return 70;  // Below freezing, the proxy sends it as a wrapped byte
    if (oil_temp <= 40) return 70;
    if (oil_temp >= 80) return 100;
    return 70 + (uint16_t)(oil_temp - 40) * 30 / 40;
}

// The game gives the redline, 7200 rpm if it does not
static uint16_t redlineRpm() {
    const uint16_t warm_red_rpm = s_input.max_rpm >= 1000 ? s_input.max_rpm : 7200;
    return (uint32_t)warm_red_rpm * redlinePercent(s_input.oil_temp) / 100;
}

// Control of the M display. Without the frame the cluster uses the redline from its coding.
// Byte 1 is the M mode: 0x01 M1, 0x0A M2, 0x03 M1 blinking, 0x04 M2 blinking.
bool canSendMDisplay() {
    const uint16_t yellow_range_rpm = 500;
    const uint16_t scale_end_rpm = 8000;
    const uint16_t red_rpm = redlineRpm();
    const uint16_t red_from_rpm = min(red_rpm, scale_end_rpm);
    const uint16_t yellow_from_rpm = min((uint16_t)(red_rpm - yellow_range_rpm), scale_end_rpm);

    const bool show_m1 = s_input.drive_mode == DM_SPORT;
    const bool show_m2 = s_input.drive_mode == DM_SPORT_PLUS;

    uint8_t m_mode = 0x00;
    if (show_m1) m_mode = 0x01;
    if (show_m2) m_mode = 0x0A;

    uint8_t frame[8] = {
        0x00, m_mode, 0x00,
        (uint8_t)((yellow_from_rpm + 25) / 50),
        (uint8_t)((red_from_rpm + 25) / 50),
        0x00, 0x00, 0x00
    };
    canSend(0x0DE, frame, sizeof(frame));
    return true;
}

// View, no CRC. Only the high nibble of byte 1 matters, 2 normal, 4-7 centre. The cluster keeps the last one.
bool canSendView() {
    uint8_t frame[8] = {0, (uint8_t)(s_input.center_view ? 0x40 : 0x20), 0, 0, 0, 0, 0, 0};
    canSend(0x405, frame, sizeof(frame));
    return true;
}

// Shift lights, no CRC. Only byte 0 matters.
// Low nibble: 1-6 that many yellow, 7 six yellow and one red, 8 all red. Bit 4 blinks them.
// Shown with manual gears. One more light every 75 rpm, all red and blinking from 200 below
// the redline, because the engine does not quite reach it.
bool canSendShiftLights() {
    const int16_t step_rpm = 75;
    const int16_t all_red_below_rpm = 200;
    const bool manual = s_input.currentGear == DRIVE && s_input.mode != SPORT && s_input.explicitGear != NONE;
    const int16_t above_first = (int16_t)s_input.rpm - ((int16_t)redlineRpm() - all_red_below_rpm - 7 * step_rpm);

    uint8_t frame[8] = {0};
    if (manual && above_first >= 0) {
        const uint8_t lights = above_first / step_rpm + 1;
        frame[0] = lights < 8 ? lights : 0x18;
    }
    canSend(0x0DF, frame, sizeof(frame));
    return true;
}
#endif

// Frames from other control units. Without them the cluster shows warnings.
bool canSendAbs() {
    static uint8_t counter = 0;
    uint8_t frame[5] = {0, (uint8_t)(0xF0 | nextCounter(counter)), 0xFE, 0xFF, 0x14};
    canSendCrc(0x36E, frame, sizeof(frame), 0xD8);
    return true;
}

bool canSendPowerSteering() {
    static uint8_t counter = 0;
    uint8_t frame[5] = {0, (uint8_t)(0xF0 | nextCounter(counter)), 0xFE, 0xFF, 0x14};
    canSendCrc(0x2A7, frame, sizeof(frame), 0x9E);
    return true;
}

// Emergency call status. Without it, or with a counter that stops, "SOS call" warning.
bool canSendEmergencyCall() {
    static uint8_t counter = 0;
    uint8_t frame[8] = {0, (uint8_t)(0xF0 | nextCounter(counter)), 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    canSendCrc(0x2C3, frame, sizeof(frame), 0x00);
    return true;
}

// Gateway alive, the low nibble of byte 0 is the counter
bool canSendGatewayAlive() {
    static uint8_t counter = 0;
    uint8_t frame[2] = {(uint8_t)(0xF0 | nextCounter(counter)), 0xFF};
    canSend(0x0C0, frame, sizeof(frame));
    return true;
}

// Engine torque. Payload from the F11, only keeps the cluster from storing it missing.
// 30 Nm at 1005 rpm. The F40 wants 0xD in the high nibble of byte 1, 0xF is an invalid signal.
bool canSendEngineTorque() {
    static uint8_t counter = 0;
    uint8_t frame[8] = {0, (uint8_t)(0xD0 | nextCounter(counter)), 0x3B, 0xB8, 0x83, 0xB4, 0x0F, 0xF1};
    canSendCrc(0x0A5, frame, sizeof(frame), 0x9F);
    return true;
}

// Idle values from an F11
bool canSendWheelTorque() {
    static uint8_t counter = 0;
    uint8_t frame[8] = {0, (uint8_t)(0x10 | nextCounter(counter)), 0x00, 0x7D, 0x8C, 0x00, 0x18, 0x10};
    canSendCrc(0x08F, frame, sizeof(frame), 0xC9);
    return true;
}

// Check control message of the gearbox, FE FF 14 means no warning. Drivetrain fault shows when it is missing or its checksum is wrong.
// The high nibble of byte 1 has to be 1.
bool canSendDrivetrainStatus() {
    static uint8_t counter = 0;
    uint8_t frame[5] = {0, (uint8_t)(0x10 | nextCounter(counter)), 0xFE, 0xFF, 0x14};
    canSendCrc(0x1A0, frame, sizeof(frame), 0x2C);
    return true;
}

// Driver assistance status. When it is missing or its checksum is wrong the cluster shows driver assistance
// restricted, collision warning failed and pedestrian warning off. The high nibble of byte 1 has to be A.
// Bytes 2 and 3 are the picture and level of the collision warning, both are needed.
bool canSendDriverAssistance() {
    static uint8_t counter = 0;
    bool warning = s_input.cruise.acc.red_car_blinking;
    uint8_t frame[8] = {0, (uint8_t)(0xA0 | nextCounter(counter)),
                        (uint8_t)(warning ? CP_CAR : CP_NONE), (uint8_t)(warning ? CL_URGENT : CL_NONE),
                        0x00, 0x00, 0x00, 0x00};
    canSendCrc(0x105, frame, sizeof(frame), 0x8F);
    return true;
}

// Indicators, no CRC. The cluster does the blinking.
// Byte 2: 0x01 normal, 0x02 fast, 0x11 lit without blinking
// Byte 3: 0x01 left, 0x02 right, 0x08 hazards
bool canSendIndicator() {
    uint8_t frame[8] = {0};
    switch (s_input.indicator_state) {
        case I_LEFT:    frame[3] = 0x01; break;
        case I_RIGHT:   frame[3] = 0x02; break;
        case I_HAZZARD: frame[3] = 0x08; break;
        case I_OFF:
        default: break;
    }
    if (frame[3]) frame[2] = 0x01;
    canSend(0x0CA, frame, sizeof(frame));
    return true;
}

// The cluster reports a fault when these are missing and accepts all zeros
bool canSendRoadSlope() {
    uint8_t frame[8] = {0};
    canSend(0x163, frame, sizeof(frame));
    return true;
}

bool canSendWheelSpeeds() {
    uint8_t frame[8] = {0};
    canSend(0x254, frame, sizeof(frame));
    return true;
}

// Rear seats, one nibble each from byte 1: 0 red (open), 1 green (fastened), 4 hides the whole picture.
// F is invalid (fault E12CA0), the cluster then keeps the last picture.
bool canSendSeatbeltDisplay() {
    uint8_t frame[8] = {0x44, 0x44, 0x44, 0x44, 0x44, 0x44, 0x44, 0x44};
    canSend(0x3C0, frame, sizeof(frame));
    return true;
}

// Road preview, no CRC, all zeros shows nothing. Not used yet.
// Byte 2: speed limit / 5, byte 3: distance / 10 m
// Byte 6 high nibble: 1 limit, 2 chicane right, 3 end of limit, 5 Y junction, 8 and A roundabout
bool canSendPreview() {
    uint8_t frame[8] = {0};
    canSend(0x2EC, frame, sizeof(frame));
    return true;
}

bool canSendParkingAssistant() {
    static uint8_t counter = 0;
    uint8_t frame[5] = {0, (uint8_t)(0xF0 | nextCounter(counter)), 0x00, 0x00, 0x00};
    canSendCrc(0x30C, frame, sizeof(frame), 0xCB);
    return true;
}

// The cluster reports a fault when these are missing and accepts all zeros. One frame per call, each every 200 ms.
// 0x385 byte 3: 0x40 opens the slot for the traffic sign
// 0x31B byte 2: label next to the outside temperature, 0x01 DSC OFF, 0x04 MDM
// 0x224: 0x01 in all bytes shows the low beam symbol
// 0x1AE: parking and fog light messages, not mapped
bool canSendUnusedStatus() {
    static const uint16_t ids[] = {0x2F4, 0x385, 0x31B, 0x1AE, 0x1DD, 0x224};
    static uint8_t next = 0;
    uint8_t frame[8] = {0};
    if (ids[next] == 0x385 && s_input.speed_limit >= 5) frame[3] = 0x40;
    if (ids[next] == 0x31B && s_input.ignition >= IG_ON) {
        if (s_input.light_esc_disabled) frame[2] = 0x01;
#ifdef M_CODING
        else if (s_input.light_tc_disabled) frame[2] = 0x04;
#endif
    }
    if (ids[next] == 0x224 && (s_input.light_lowbeam || s_input.light_highbeam)) memset(frame, 0x01, sizeof(frame));
    canSend(ids[next], frame, sizeof(frame));
    next = (next + 1) % (sizeof(ids) / sizeof(ids[0]));
    return true;
}

// Crash status of the airbag unit, FF means no data. Do not send zeros.
bool canSendCrashStatus() {
    static uint8_t counter = 0;
    uint8_t frame[8] = {0, (uint8_t)(0xF0 | nextCounter(counter)), 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    canSendCrc(0x0AB, frame, sizeof(frame), 0x00);
    return true;
}

// Meaning not known. The cluster reports a fault when they are missing or the checksum is wrong. The
// high nibble of byte 1 is fixed for each. 0x294 and 0x319 look like check control messages, where
// FE FF 14 means no warning.
bool canSendUnknown294() {
    static uint8_t counter = 0;
    uint8_t frame[5] = {0, (uint8_t)(0xC0 | nextCounter(counter)), 0xFE, 0xFF, 0x14};
    canSendCrc(0x294, frame, sizeof(frame), 0xF9);
    return true;
}

bool canSendUnknown319() {
    static uint8_t counter = 0;
    uint8_t frame[5] = {0, (uint8_t)(0x40 | nextCounter(counter)), 0xFE, 0xFF, 0x14};
    canSendCrc(0x319, frame, sizeof(frame), 0x72);
    return true;
}

bool canSendUnknown220() {
    static uint8_t counter = 0;
    uint8_t frame[8] = {0, (uint8_t)(0xA0 | nextCounter(counter)), 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    canSendCrc(0x220, frame, sizeof(frame), 0x00);
    return true;
}

// Battery electronics in the i3, meaning on the F40 is not known
bool canSendBatteryStatus() {
    uint8_t frame[8] = {0};
    canSend(0x426, frame, sizeof(frame));
    return true;
}

// Power gauge, 12 bits: 0 = 100 % charging, 1000 = 0 %, 2000 = 100 % power.
// The proxy sends -1000 to 1000. It is the accelerator position for now, not the real engine power.
bool canSendPowerGauge() {
    uint16_t power = 1000 + constrain(s_input.power, -1000, 1000);
    uint8_t frame[8] = {0, 0, 0, 0, (uint8_t)(power & 0xFF), (uint8_t)((power >> 8) & 0x0F), 0, 0};
    canSend(0x2AE, frame, sizeof(frame));
    return true;
}

// Central locking and lids, no CRC. Payload from the i3: doors closed. The door symbols
// come from check controls, see canSendDoorOpenFrontLeft.
// Bit 0x04 in byte 2 is the bonnet
bool canSendCentralLocking() {
    uint8_t frame[8] = {0x81, 0x00, (uint8_t)(s_input.doors.bonnet_open ? 0x04 : 0x00), 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    canSend(0x2FC, frame, sizeof(frame));
    return true;
}

// The next three only keep the cluster from storing them missing. No CRC, all zeros is
// accepted and shows nothing.
bool canSendDscStatus() {
    uint8_t frame[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    canSend(0x173, frame, sizeof(frame));
    return true;
}

bool canSendDrivingLightsStatus() {
    uint8_t frame[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    canSend(0x314, frame, sizeof(frame));
    return true;
}

bool canSendSpeedConversionFactor() {
    uint8_t frame[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    canSend(0x3CB, frame, sizeof(frame));
    return true;
}

// Vehicle state, no CRC. Byte 2 low nibble 0 is energy state good.
bool canSendVehicleState() {
    uint8_t frame[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    canSend(0x3A0, frame, sizeof(frame));
    return true;
}

// Ambient brightness, no CRC. When dark (byte 0 below about 0x0C) the display follows the
// headlights: night design with the lights on, day design with them off. Bright keeps day design.
bool canSendAmbientBrightness() {
    static bool day_design = false;

    uint8_t frame[8] = {(uint8_t)(day_design ? 0x30 : 0x00), 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    canSend(0x2A5, frame, sizeof(frame));
    return true;
}

// High beam assistant status, no CRC. Byte 0 bit 1 shows the green "A", 0xFF is invalid. 0x01 is
// off. The "A" is not in 0x21A, all of its bits were swept on the bench.
bool canSendHighBeamAssist() {
    bool high_beam_assist = s_input.ignition >= IG_ON && s_input.high_beam_assist;

    uint8_t frame[8] = {(uint8_t)(high_beam_assist ? 0x02 : 0x01), 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00};
    canSend(0x36A, frame, sizeof(frame));
    return true;
}

// Cruise control, ACC and limiter. Layout from a BMW i4 log and bench tests. Shows at standstill too.
// Byte 2: 0x80 active, 0x00 gray. Added to 0x80: 0x40 car ahead, 0x20 car driving away, 0x10 gray with a blinking car,
//         0x08 gray bars, 0x04 red bars and a red blinking car
// Byte 3: 0x11 cruise, 0x15 cruise with ASSIST, 0x12 ACC, 0x13 ACC with ASSIST, 0x14 ACC with AUTO
//         0x30 LIM ASSIST, with byte 2 0x00, byte 4 0xD8 (gray 0xD4) and byte 5 0x00
// Byte 5: distance bars 1-4 as 0x20, 0x40, 0x60, 0x80. ACC without bars draws its symbol too low,
//         plain cruise always has it there on a cluster coded for ACC.
// Bytes 6-7: set speed * 16, low nibble 0xA green, 0x6 gray, 0x2 off. Breaks above 260 km/h.
bool canSendCruiseControl() {
    static uint8_t counter = 0;

    const auto& cruise = s_input.cruise;
    uint8_t frame[8] = {0, (uint8_t)(0x40 | nextCounter(counter)), 0x00, 0x00, 0xC0, 0x00, 0x02, 0x00};
    if (s_input.ignition >= IG_ON && cruise.enabled && cruise.speed > 0) {
        const uint16_t set_speed = min(cruise.speed, (uint16_t)260) * 16 + 0x0A;
        frame[2] = 0x80;
        frame[3] = 0x11;
        frame[5] = 0x80;
        frame[6] = (uint8_t)(set_speed & 0xFF);
        frame[7] = (uint8_t)(set_speed >> 8);
        if (cruise.acc.distance > 0) {
            if (cruise.acc.yellow_car_static) frame[2] |= 0x40;
            frame[3] = 0x12;
            frame[5] = cruise.acc.distance << 5;
        }
    }
    canSendCrc(0x1C3, frame, sizeof(frame), 0xB2);
    return true;
}

// Steering assistant and assistance mode menu, no CRC. Only a cluster coded for lane assistance reads it, and
// stores a fault without it. All zeros shows nothing. This is steering assist, not lane departure warning.
// Byte 0: low nibble 0x8 shows the menu, 0x0 nothing, 0x5 "Press button for activation"
//         High nibble is the chosen mode: 1 steering assistant, 2 distance control, 3 assisted driving,
//         4 assisted driving plus. With 0 the menu says "not available" and goes away after about 8 s.
// Bytes 1-3: menu icons, 4 bits each, low nibble first: lane steering, ACC, steering with a car ahead,
//            steering in traffic, the last two again. 1 gray, 2 white, 3 green and lights its lamp, 4 hidden.
// Byte 4: 0xEE and 0xFF hide the lamp
// Lamp without the menu: 0x08 0x04 for 9 s, then 0x08 0x03. A green steering wheel left of the ACC bars.
bool canSuppressSteeringAssist() {
    uint8_t frame[8] = {0};
    canSend(0x1DF, frame, sizeof(frame));
    return true;
}

// Read with the lane assistance coding too, no CRC. The cluster stores a fault without it, no content found.
bool canSuppressAssist21D() {
    uint8_t frame[8] = {0};
    canSend(0x21D, frame, sizeof(frame));
    return true;
}

// Lane lines and lane change arrows on a small road above the speed, read with the lane assistance coding. The high
// nibble of byte 1 has to be 8.
// Byte 2: lane lines, bits 0-1 right, bits 2-3 left. 0 off, 1 green, 2 blinking green, 3 white.
// Byte 6: lane change arrows, not used. Bits 0-2 right, bits 3-5 left. 0 off, 1 white, 2 green, 3 red with a red glow
//         on both sides, 4-7 nothing. Green and red were only tried on the right.
// Byte 7: low nibble 0xF shows "Driver assistance restricted."
// The lines show with the ignition on when the game has a lane camera.
static uint8_t laneLine(bool seen, bool warning) {
    if (warning) return 2;
    return seen ? 1 : 3;
}

bool canSendLaneAssist() {
    static uint8_t counter = 0;
    uint8_t lines = 0;
    if (s_input.ignition >= IG_ON && s_input.lane_camera) {
        lines = laneLine(s_input.lane_line_right, s_input.lane_warning_right)
              | laneLine(s_input.lane_line_left, s_input.lane_warning_left) << 2;
    }
    uint8_t frame[8] = {0, (uint8_t)(0x80 | nextCounter(counter)), lines, 0x00, 0x00, 0x00, 0x00, 0x00};
    canSendCrc(0x203, frame, sizeof(frame), 0x0B);
    return true;
}

bool canSendSeatbelt() {
    static uint8_t counter = 0;
    uint8_t frame[7] = {0, (uint8_t)(0xE0 | nextCounter(counter)), 0xF1, 0xF0, 0xF2, 0xF2, 0xFE};
    canSendCrc(0x297, frame, sizeof(frame), 0x28);
    return true;
}

bool canSendTirePressure() {
    static uint8_t counter = 0;
    uint8_t frame[5] = {0, (uint8_t)(0xF0 | nextCounter(counter)), 0xA2, 0xA0, 0xA0};
    canSendCrc(0x369, frame, sizeof(frame), 0xC5);
    return true;
}

// Traffic sign recognition. A cluster coded for it shows the sign in an on-board computer entry.
// Byte 0: 1 speed limit, 2 end of the limit, higher bits show dashes. Byte 1: km/h / 5, 5-150 tested.
// Byte 2 has to be non-zero or nothing shows. Bytes 3-7 don't change the limit sign. Random frames
// also showed other sign shapes and "not available in this country", not mapped yet.
// All zeros is accepted as no sign, all 0xFF counts as an invalid signal.
bool canSendTrafficSign() {
    uint8_t frame[8] = {0};
    if (s_input.speed_limit >= 5) {
        uint16_t limit = s_input.speed_limit / 5;
        frame[0] = 0x01;
        frame[1] = limit > 0xFF ? 0xFF : (uint8_t)limit;
        frame[2] = 0x01;
    }
    canSend(0x287, frame, sizeof(frame));
    return true;
}

// Speed readout, no CRC.
// Byte 0: 0x81 shows a second speed in mph, converted by the cluster
// Byte 6: low nibble moves the speed number, 1 up, 0 no change, others down
bool canSendSecondSpeed() {
    uint8_t frame[8] = {(uint8_t)(s_input.show_mph ? 0x81 : 0x00), 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    canSend(0x3CE, frame, sizeof(frame));
    return true;
}

bool canSendHandbrake() {
    static uint8_t counter = 0;
    uint8_t frame[5] = {0, (uint8_t)(0xF0 | nextCounter(counter)), 0x38, 0x00,
                        (uint8_t)(s_input.handbrake ? 0x15 : 0x14)};
    canSendCrc(0x36F, frame, sizeof(frame), 0x17);
    return true;
}

// Meaning not known. The cluster reports a fault when it is missing.
bool canSendUnknown1F6() {
    uint8_t frame[2] = {0x80, 0xF0};
    canSend(0x1F6, frame, sizeof(frame));
    return true;
}

bool canSendLights() {
    static uint8_t last_value = 0xFF;
    static uint8_t counter = 0;
    counter++;

    uint8_t lights = 0;
    const bool low_beam = s_input.light_lowbeam || s_input.light_highbeam;
    if (s_input.ignition >= IG_ON && !low_beam) lights |= L_SIDE_LIGHT; // As daytime lights
    if (s_input.light_highbeam) lights |= L_HIGH_BEAM;
    if (s_input.light_fog) lights |= L_FRONT_FOG | L_REAR_FOG;

    if (lights != last_value || counter % 20 == 0) {
        last_value = lights;
        counter = 0;
        uint8_t frame[3] = {lights, 0xC0, 0xF7};
        canSend(0x21A, frame, sizeof(frame));
        return true;
    }
    return false;
}

// Dial lighting, 0x00 dim to 0xFD bright. The dials cannot be turned off.
bool canSendBacklight() {
    uint8_t frame[2] = {(uint8_t)(s_input.ignition == IG_OFF ? 0x00 : 0xFD), 0xFF};
    canSend(0x202, frame, sizeof(frame));
    return true;
}

bool canSendDriveMode() {
    static uint8_t counter = 0;

    // 2 COMFORT+, 4 SPORT, 5 SPORT+, 7 ECO PRO
    uint8_t mode;
    switch (s_input.drive_mode) {
        case DM_COMFORT:    mode = 2; break;
        case DM_ECO_PRO:    mode = 7; break;
        case DM_SPORT:      mode = 4; break;
        case DM_SPORT_PLUS: mode = 5; break;
        default:            mode =s_input.mode == SPORT ? 4 : 2; break;
    }

    uint8_t frame[7] = {0, (uint8_t)(0xF0 | nextCounter(counter)), 0x00, 0x00, mode, 0x11, 0xC0};
    canSendCrc(0x3A7, frame, sizeof(frame), 0x4A);
    return true;
}

// The mode text of the F40. The cluster reports a fault when the frame is missing.
bool canSendDriveExperienceMode() {
    // 1 SPORT, 2 SPORT+, 4 COMFORT, 7 ECO PRO
    uint8_t mode;
    switch (s_input.drive_mode) {
        case DM_COMFORT:    mode = 4; break;
        case DM_ECO_PRO:    mode = 7; break;
        case DM_SPORT:      mode = 1; break;
        case DM_SPORT_PLUS: mode = 2; break;
        default:            mode = s_input.mode == SPORT ? 1 : 4; break;
    }

    uint8_t frame[8] = {0x00, mode, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    canSend(0x3D8, frame, sizeof(frame));
    return true;
}

// The cluster reports a fault when the frame is missing. Other content probably shows "start&stop not available".
bool canSendStartStopStatus() {
    uint8_t frame[8] = {0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00, 0x00};
    canSend(0x30B, frame, sizeof(frame));
    return true;
}

// BC button on the turn signal stalk (from CarCluster). Each press steps the line under the
// speedometer.
bool canSendSteeringColumnButtons() {
    // bc_pressed keeps a press shorter than the send interval
    bool pressed = s_input.bc_button || s_input.bc_pressed;
    s_input.bc_pressed = false;

    uint8_t frame[2] = {(uint8_t)(pressed ? 0x40 : 0x00), 0xFF};
    canSend(0x1EE, frame, sizeof(frame));
    return true;
}

// Fuel sender resistance in 0.1 ohm, measured on an F40 cluster. Its needle is full at about 45 l,
// the cluster counts up to 50 l. Adapt the table if yours is coded for another tank.
// 250 and 10000 are read as a broken sender and the gauge stops until the next ignition cycle.
FuelLevelPoint fuelTable[] = {
    {1.000f,   785},
    {0.966f,   812},
    {0.937f,   870},
    {0.872f,  1000},
    {0.799f,  1120},
    {0.720f,  1250},
    {0.682f,  1322},
    {0.668f,  1370},
    {0.630f,  1500},
    {0.594f,  1620},
    {0.556f,  1750},
    {0.532f,  1870},
    {0.508f,  2000},
    {0.459f,  2250},
    {0.411f,  2500},
    {0.349f,  3000},
    {0.288f,  3500},
    {0.227f,  4000},
    {0.167f,  4500},
    {0.114f,  5000},
    {0.084f,  5500},
    {0.054f,  6000},
    {0.023f,  6500},
    {0.002f,  7000},
    {0.000f,  7500}
};

uint16_t interpolateFuel(float percent, struct FuelLevelPoint table[], int size) {
    for (int i = 0; i < size - 1; ++i) {
        if (percent >= table[i + 1].fuel_percent) {
            float range = table[i].fuel_percent - table[i + 1].fuel_percent;
            float alpha = (percent - table[i + 1].fuel_percent) / range;
            return (uint16_t)(table[i + 1].meter_level +
                              alpha * ((float)table[i].meter_level - (float)table[i + 1].meter_level) + 0.5f);
        }
    }

    return table[size - 1].meter_level;
}

bool canSendFuel() {
    float fuel = (float)s_input.fuel / 1000.f;
    if (fuel > 1.0f) fuel = 1.0f;
    if (fuel < 0.0f) fuel = 0.0f;

    uint16_t level = interpolateFuel(fuel, fuelTable, sizeof(fuelTable) / sizeof(fuelTable[0]));

    // Left and right tank chamber
    uint8_t frame[5] = {
        (uint8_t)(level & 0xFF), (uint8_t)(level >> 8),
        (uint8_t)(level & 0xFF), (uint8_t)(level >> 8),
        0x00
    };
    canSend(0x349, frame, sizeof(frame));
    return true;
}

static uint16_t elapsedMs(uint32_t& last) {
    uint32_t now = millis();
    uint32_t dt = now - last;
    last = now;
    return dt > 1000 ? 1000 : (uint16_t)dt;
}

// Injected fuel (256 ul per count) and distance (cm) counters, the cluster works out the
// consumption and range from them. Frames from CarCluster, units from
// fatihcesur/bmw-f30-cluster-simhub.
// Byte 2 is the temperature gauge.
bool canSendFuelConsumption() {
#ifdef M_CODING
    // Oil temperature. The gauge shows byte / 2 + 51 °C, checked at 75, 100, 120, 140 and 150 °C.
    const uint8_t gauge = constrain(2 * (int)s_input.oil_temp - 102, 0, 0xFE);
#else
    // Coolant temperature, scale not checked
    const uint8_t gauge = min(s_input.water_temp + 48, 0xFE);
#endif

    static uint32_t last_ms = 0;
    static uint32_t remainder = 0;
    static uint32_t total_ul = 0;

    // s_input.fuel_injection is microliters per 100 ms
    remainder += (uint32_t)s_input.fuel_injection * elapsedMs(last_ms);
    total_ul += remainder / 100;
    remainder %= 100;

    uint8_t frame[8] = {
        0,
        (uint8_t)(total_ul >> 8),
        gauge,
        0x64, 0x64, 0x64, 0x01, 0xF1
    };
    canSendCrc(0x2C4, frame, sizeof(frame), 0xC6);
    return true;
}

bool canSendDistance() {
    static uint8_t counter = 0;
    static uint32_t last_ms = 0;
    static uint32_t remainder = 0;
    static uint16_t distance_cm = 0;

    // s_input.speed is km/h * 10, and 1 km/h is 1 cm per 36 ms
    remainder += (uint32_t)s_input.speed * elapsedMs(last_ms);
    distance_cm += (uint16_t)(remainder / 360);
    remainder %= 360;

    uint8_t frame[5] = {
        0,
        (uint8_t)(0xF0 | nextCounter(counter)),
        (uint8_t)(distance_cm & 0xFF), (uint8_t)(distance_cm >> 8),
        0xF2
    };
    canSendCrc(0x2BB, frame, sizeof(frame), 0xDE);
    return true;
}

// Check control messages
void canSendErrorLight(uint16_t light_id, bool enable) {
    uint8_t frame[] = {
        0x40,
        static_cast<uint8_t>(light_id & 0xFF),
        static_cast<uint8_t>((light_id >> 8) & 0xFF),
        static_cast<uint8_t>(enable ? 0x29 : 0x28),
        0xFF, 0xFF, 0xFF, 0xFF
    };
    canSend(0x5C0, frame, sizeof(frame));
}

bool canSuppressService() {
    canSendErrorLight(SERVICE_LIGHT, false);
    return true;
}

// The cluster raises these warnings again, so they have to be sent all the time.
// The steering symbol blinks at 220 ms.
// The red belt and airbag symbols only react to 0x581, the ID of the airbag unit.
bool canSuppressRestraint() {
    static const uint16_t ids[] = {RESTRAINT_SYSTEM, 77, 389, 390};
    static uint8_t next = 0;
    uint16_t id = ids[next];
    next = (next + 1) % 4;
    uint8_t frame[8] = {0x40, (uint8_t)id, (uint8_t)(id >> 8), 0x28, 0xFF, 0xFF, 0xFF, 0xFF};
    canSend(0x581, frame, sizeof(frame));
    return true;
}

bool canSuppressSteering() {
    canSendErrorLight(STEERING_SYSTEM, false);
    return true;
}

#define DEFINE_CAN_SEND_SYMBOL(fn_name, signal_expr, symbol_const, interval, offset) \
    bool fn_name() {                                                                 \
        static bool last_value = false;                                              \
        static uint8_t counter = offset;                                             \
        bool value = (signal_expr) && (s_input.ignition >= IG_ON);                   \
        counter++;                                                                   \
        if (value != last_value || (counter % (interval) == 0)) {                    \
            last_value = value;                                                      \
            counter = 0;                                                             \
            canSendErrorLight(symbol_const, value);                                  \
            return true;                                                             \
        }                                                                            \
        return false;                                                                \
    }

// Interval = 200 ms
DEFINE_CAN_SEND_SYMBOL(canSendEngineTempYellowSymbol, s_input.engine_temp_yellow && !s_input.engine_temp_red, OVERHEAT_YELLOW, 25, 0)
DEFINE_CAN_SEND_SYMBOL(canSendEngineTempRedSymbol, s_input.engine_temp_red, OVERHEAT_RED, 25, 1)
DEFINE_CAN_SEND_SYMBOL(canSendCheckEngineSymbol, s_input.check_engine, CHECK_ENGINE, 25, 2)
DEFINE_CAN_SEND_SYMBOL(canSendClutchTempSymbol, s_input.clutch_temp, GEARBOX_TEMP_YELLOW, 25, 3)
DEFINE_CAN_SEND_SYMBOL(canSendOilWarningSymbol, s_input.oil_warn, OIL_RED, 25, 4)
DEFINE_CAN_SEND_SYMBOL(canSendBatteryWarningSymbol, s_input.battery_warn , BATTERY_RED, 25, 5)
DEFINE_CAN_SEND_SYMBOL(canSendTireDeflatedFl, s_input.tires.fl_deflated, LOW_TIRE_PRESSURE_FRONT_LEFT, 25, 7)
DEFINE_CAN_SEND_SYMBOL(canSendTireDeflatedFr, s_input.tires.fr_deflated, LOW_TIRE_PRESSURE_FRONT_RIGHT, 25, 8)
DEFINE_CAN_SEND_SYMBOL(canSendTireDeflatedRl, s_input.tires.rl_deflated, LOW_TIRE_PRESSURE_REAR_LEFT, 25, 9)
DEFINE_CAN_SEND_SYMBOL(canSendTireDeflatedRr, s_input.tires.rr_deflated, LOW_TIRE_PRESSURE_REAR_RIGHT, 25, 10)
DEFINE_CAN_SEND_SYMBOL(canSendTireDeflatedAll, s_input.tires.all_deflated, LOW_TIRE_PRESSURE_ALL, 25, 11)
// Stays on until the ignition is switched off
DEFINE_CAN_SEND_SYMBOL(canSendRadiatorSymbol, s_input.radiator_warn, COOLANT_LOW, 25, 12)
DEFINE_CAN_SEND_SYMBOL(canSendDoorOpenFrontLeft, s_input.doors.fl_open, DOOR_OPEN_FRONT_LEFT, 25, 13)
DEFINE_CAN_SEND_SYMBOL(canSendDoorOpenFrontRight, s_input.doors.fr_open, DOOR_OPEN_FRONT_RIGHT, 25, 14)
DEFINE_CAN_SEND_SYMBOL(canSendDoorOpenRearLeft, s_input.doors.rl_open, DOOR_OPEN_REAR_LEFT, 25, 22)
DEFINE_CAN_SEND_SYMBOL(canSendDoorOpenRearRight, s_input.doors.rr_open, DOOR_OPEN_REAR_RIGHT, 25, 23)
DEFINE_CAN_SEND_SYMBOL(canSendTailgateOpen, s_input.doors.tailgate_open, BOOT_OPEN, 25, 15)
DEFINE_CAN_SEND_SYMBOL(canSendBonnetOpen, s_input.doors.bonnet_open, BONNET_OPEN, 25, 6)
DEFINE_CAN_SEND_SYMBOL(canSendBrakeTempSymbol, s_input.brake_temp, HIGH_BRAKE_LOAD, 25, 20)
DEFINE_CAN_SEND_SYMBOL(canSendGearIssueSymbol, s_input.gear_issue, TRANSMISSION_DRIVE_MODERATELY, 25, 21)
// DSC off covers traction control off. Both light the same OFF lamp, the text is different.
DEFINE_CAN_SEND_SYMBOL(canSendEscDisabledSymbol, s_input.light_esc_disabled, DSC_TRIANGLE_DOUBLE, 25, 16)
#ifndef M_CODING  // Shows MDM instead, see canSendUnusedStatus
DEFINE_CAN_SEND_SYMBOL(canSendTcDisabledSymbol, s_input.light_tc_disabled && !s_input.light_esc_disabled, DTC_MODE, 25, 26)
#endif
DEFINE_CAN_SEND_SYMBOL(canSendBeaconSymbol, s_input.light_beacon, ALARM_LIGHT, 25, 17)
DEFINE_CAN_SEND_SYMBOL(canSendYellowTriangle, s_input.yellow_triangle, YELLOW_TRIANGLE, 25, 18)
DEFINE_CAN_SEND_SYMBOL(canSendRedTriangle, s_input.red_triangle, RED_TRIANGLE, 25, 19)
DEFINE_CAN_SEND_SYMBOL(canSendCheckeredFlag, s_input.checkered_flag, CHECKERED_FLAG, 25, 23)
DEFINE_CAN_SEND_SYMBOL(canSendLimitYellow, s_input.limit_yellow, LIMIT_YELLOW, 25, 24)
DEFINE_CAN_SEND_SYMBOL(canSendLimitRed, s_input.limit_red, LIMIT_RED, 25, 25)

// Interval = 50 ms
// One DSC lamp for both, it flashes as the game pulses the bits
DEFINE_CAN_SEND_SYMBOL(canSendEscSymbol, s_input.light_esc_active || s_input.light_tc_active, DSC_TRIANGLE_SYMBOL_ONLY, 100, 2)

bool canSendCustomSymbol() {
    static bool last_state = false;
    static uint16_t last_number = 0;
    static uint8_t counter = 0;
    const bool changed = s_input.custom_light != last_number || last_state != s_input.custom_light_on;

    if (changed || (++counter % 10 == 0)) {
        last_state = s_input.custom_light_on;
        last_number = s_input.custom_light;
        counter = 0;
        canSendErrorLight(last_number, last_state);
        return true;
    }
    return false;
}

// The cluster takes the time as a diagnostic write, UDS 2E D1 13 to address 0x60: hour, minute,
// second, day, month, year (big endian), 00. It needs two ISO-TP frames, the second is sent by
// canSetClockRest. Written when 0x2F8 says that no time is set, with a default time until the PC
// has sent one, and once when the PC time arrives.
static uint8_t s_clock_rest[8];
static bool s_clock_rest_pending = false;
static bool s_clock_not_set = false;

void handleClusterClock(const uint8_t* data) {
    s_clock_not_set = data[0] == 0xFD;
}

bool canSetClock() {
    static uint8_t since_write_s = 255;
    static bool pc_time_written = false;

    if (since_write_s < 255) since_write_s++;
    bool pc_time_new = s_input.time_valid && !pc_time_written;
    if (since_write_s < 20 || (!s_clock_not_set && !pc_time_new)) return false;

    pc_time_written = s_input.time_valid;
    s_clock_not_set = false;
    since_write_s = 0;

    uint8_t first[8] = {0x60, 0x10, 0x0B, 0x2E, 0xD1, 0x13, s_input.time_hour, s_input.time_minute};
    canSend(0x6F1, first, sizeof(first));

    s_clock_rest[0] = 0x60;
    s_clock_rest[1] = 0x21;
    s_clock_rest[2] = s_input.time_second;
    s_clock_rest[3] = s_input.time_day;
    s_clock_rest[4] = s_input.time_month;
    s_clock_rest[5] = (uint8_t)(s_input.time_year >> 8);
    s_clock_rest[6] = (uint8_t)s_input.time_year;
    s_clock_rest[7] = 0x00;
    s_clock_rest_pending = true;
    return true;
}

bool canSetClockRest() {
    if (!s_clock_rest_pending) return false;
    s_clock_rest_pending = false;
    canSend(0x6F1, s_clock_rest, sizeof(s_clock_rest));
    return true;
}

#ifdef READ_FRAMES_FROM_CLUSTER_2CA
void handle2CA(const uint8_t* data) {
    float temp_c = (data[0] / 2.0f) - 40.0f;
    serial_printf(pc, "[CAN2CA] Outside Temp: %.1f°C\n", temp_c);
}
#endif

#ifdef READ_FRAMES_FROM_CLUSTER_330
void handle330(const uint8_t* data) {
    uint16_t range = (((uint16_t)data[7] << 8) | data[6]) / 16;
    // R is the level in half litres, L is not checked
    serial_printf(pc, "[CAN330] AvgFuel: %u L, L: %u, R: %u, Range: %u km\n", data[3], data[4], data[5], range);
}
#endif

static const CanHandlerEntry handlers[] = {
    { 0x2F8, handleClusterClock },
#ifdef READ_FRAMES_FROM_CLUSTER_2CA
    { 0x2CA, handle2CA },
#endif
#ifdef READ_FRAMES_FROM_CLUSTER_330
    { 0x330, handle330 },
#endif
};
static const size_t handler_count = sizeof(handlers) / sizeof(handlers[0]);

const int MaxQueueSize = 64;
bool (*canQueue[MaxQueueSize])();
int queueHead = 0;
int queueTail = 0;

bool queueIsEmpty() { return queueHead == queueTail; }
bool queueIsFull() { return ((queueTail + 1) % MaxQueueSize) == queueHead; }
void queuePush(bool (*f)()) { if (!queueIsFull()) { canQueue[queueTail] = f; queueTail = (queueTail + 1) % MaxQueueSize; } }
bool (*queuePop())() { if (!queueIsEmpty()) { bool (*f)() = canQueue[queueHead]; queueHead = (queueHead + 1) % MaxQueueSize; return f; } return nullptr; }

void setup() {
#ifdef LED_BUILTIN
    pinMode(LED_BUILTIN, OUTPUT);
#endif

    serialBegin();

    canBegin();
}

void loop() {
    uint32_t now_us = micros();
    uint32_t now_ms = now_us / 1000;

    // Every 10 ms
    if (now_ms - s_timers.lastTime >= 10) {
        s_timers.lastTime = now_ms;

        // 20 ms
        if (s_timers.canCounter % 2 == 0) {
            queuePush(canSendRPM);
            queuePush(canSendSpeed);
            queuePush(canSuppressSteering);
            queuePush(canSuppressRestraint);
            queuePush(canSuppressRestraint);
            queuePush(canSendDrivetrainStatus);
        }
        // 50 ms
        if (s_timers.canCounter % 5 == 1) {
            queuePush(canSendEscSymbol);
            queuePush(canSendPowerGauge);
            queuePush(canSendRoadSlope);
            queuePush(canSendIndicator);
#ifdef M_CODING
            queuePush(canSendShiftLights);
#endif
            queuePush(canSendDriverAssistance);
            queuePush(canSendWheelSpeeds);
            queuePush(canSendLights);
            queuePush(canSendAcceleratorPedal);
            queuePush(canSendWheelTorque);
        }
        // 100 ms group 1
        if (s_timers.canCounter % 10 == 3) {
            queuePush(canSendNetworkManagement);
            queuePush(canSendIgnitionFrame);
            queuePush(canSendVehicleStatus);
            queuePush(canSendGearboxData);
            queuePush(canSendEngineTemperatures);
#ifdef M_CODING
            queuePush(canSendMDisplay);
            queuePush(canSendView);
#endif
            queuePush(canSendUnknown1F6);
            queuePush(canSendHandbrake);
            queuePush(canSendFuel);
            queuePush(canSendFuelConsumption);
            queuePush(canSendDistance);
            queuePush(canSendAbs);
            queuePush(canSendPowerSteering);
            queuePush(canSendCruiseControl);
        }
        // 100 ms group 2
        if (s_timers.canCounter % 10 == 7) {
            queuePush(canSendSeatbelt);
            queuePush(canSendTirePressure);
            queuePush(canSendTrafficSign);
            queuePush(canSendSecondSpeed);
            queuePush(canSendSteeringColumnButtons);
            queuePush(canSendGatewayAlive);
            queuePush(canSendEngineTorque);
            queuePush(canSendCentralLocking);
            queuePush(canSendDscStatus);
            queuePush(canSendDrivingLightsStatus);
            queuePush(canSendSpeedConversionFactor);
            queuePush(canSendDriveExperienceMode);
            queuePush(canSendBatteryStatus);
            queuePush(canSendSeatbeltDisplay);
            queuePush(canSendPreview);
            queuePush(canSendParkingAssistant);
            queuePush(canSuppressSteeringAssist);
            queuePush(canSuppressAssist21D);
            queuePush(canSendLaneAssist);
        }
        // 200 ms group 1
        if (s_timers.canCounter % 20 == 9) {
            queuePush(canSendEngineTempYellowSymbol);
            queuePush(canSendEngineTempRedSymbol);
            queuePush(canSendCheckEngineSymbol);
            queuePush(canSendClutchTempSymbol);
            queuePush(canSendOilWarningSymbol);
            queuePush(canSendBatteryWarningSymbol);
            queuePush(canSendCustomSymbol);
            queuePush(canSendTireDeflatedFl);
            queuePush(canSendTireDeflatedFr);
            queuePush(canSendTireDeflatedRl);
            queuePush(canSendTireDeflatedRr);
            queuePush(canSendTireDeflatedAll);
            queuePush(canSendRadiatorSymbol);
            queuePush(canSendEmergencyCall);
            queuePush(canSendStartStopStatus);
            queuePush(canSendCrashStatus);
            queuePush(canSendUnknown294);
            queuePush(canSendUnknown319);
            queuePush(canSendUnknown220);
            queuePush(canSendUnusedStatus);
            queuePush(canSendUnusedStatus);
            queuePush(canSendUnusedStatus);
            queuePush(canSendUnusedStatus);
            queuePush(canSendUnusedStatus);
            queuePush(canSendUnusedStatus);
        }
        // 200 ms group 2
        if (s_timers.canCounter % 20 == 19) {
            queuePush(canSendDoorOpenFrontLeft);
            queuePush(canSendDoorOpenFrontRight);
            queuePush(canSendDoorOpenRearLeft);
            queuePush(canSendDoorOpenRearRight);
            queuePush(canSendTailgateOpen);
            queuePush(canSendBonnetOpen);
            queuePush(canSendBrakeTempSymbol);
            queuePush(canSendGearIssueSymbol);
            queuePush(canSendEscDisabledSymbol);
#ifndef M_CODING
            queuePush(canSendTcDisabledSymbol);
#endif
            queuePush(canSendBeaconSymbol);
            queuePush(canSendYellowTriangle);
            queuePush(canSendRedTriangle);
            queuePush(canSendCheckeredFlag);
            queuePush(canSendLimitYellow);
            queuePush(canSendLimitRed);
            queuePush(canSendHighBeamAssist);
            queuePush(canSendAmbientBrightness);
        }
        // 500 ms
        if (s_timers.canCounter % 50 == 5) {
            queuePush(canSuppressService);
        }
        // 1 s
        if (s_timers.canCounter % 100 == 35) {
            queuePush(canSetClock);
            queuePush(canSendBacklight);
            queuePush(canSendDriveMode);
            queuePush(canSendVehicleState);
        }
        if (s_timers.canCounter % 100 == 41) {
            queuePush(canSetClockRest);
        }
        s_timers.canCounter++;
    }

    // Space out the frames, see CAN_FRAME_INTERVAL_US in config.h. Tasks that sent nothing
    // do not hold up the next one.
    if (now_us - s_timers.lastTaskTime >= CAN_FRAME_INTERVAL_US) {
        bool (*task)() = queuePop();
        if (task && task()) {
            s_timers.lastTaskTime = now_us;
        }
    }

    serialPoll();

    canPoll(handlers, handler_count);
}
