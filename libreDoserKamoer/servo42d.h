
// the MKS SERVO42D module speaks 38 400 baud on Serial1 (pins 44/43)
const int SERVO_BAUD = 38400;
const int PULSES_PER_REVOLUTION = 3200;
const int REVOLUTIONS_PER_FLUSH = 25;
const int ACCELERATION = 128;
const int MAX_SPEED[7] = {120, 120, 120, 60, 60, 60, 120};
const int WORK_CURRENT[7] = {1000, 1000, 1000, 600, 600, 600, 200};

// ================= Read-only commands =================
const uint8_t CODE_READ_ENCODER_MULTI_TURN = 0x30;
const uint8_t CODE_READ_IO_STATUS = 0x34;
const uint8_t CODE_READ_VERSION = 0x40;
const uint8_t CODE_READ_USER_ID = 0x42;
const uint8_t CODE_READ_ALL_PARAMS = 0x47;
const uint8_t CODE_READ_STATUS = 0x48;

// ================= Write-only / control commands =================
const uint8_t CODE_CALIBRATE_ENCODER = 0x80;
const uint8_t CODE_SET_WORK_MODE = 0x82;
const uint8_t WORK_MODE_SR_OPEN = 0x03;
const uint8_t WORK_MODE_SR_CLOSE = 0x04;
const uint8_t WORK_MODE_SR_vFOC = 0x05;
const uint8_t CODE_SET_WORK_CURRENT = 0x83;
const uint8_t CODE_SET_SUBDIVISIONS = 0x84;
const uint8_t CODE_AUTOMATIC_SCREEN_OFF = 0x87;
const uint8_t CODE_SET_HOLD_CURRENT = 0x9B;
const uint8_t CODE_SET_MICROSTEP_INTERP = 0x89;
const uint8_t CODE_SET_BAUDRATE = 0x8A;
const uint8_t CODE_SET_SLAVE_ADDRESS = 0x8B;
const uint8_t CODE_SET_RESPONSE_METHOD = 0x8C;
const uint8_t CODE_SET_GROUP_ADDRESS = 0x8D;
const uint8_t CODE_SET_MODBUS_MODE = 0x8E;
const uint8_t CODE_SET_BUTTON_LOCK = 0x8F;
const uint8_t CODE_SET_LIMIT_TRIGGER_LEVEL = 0x90;
const uint8_t CODE_GO_HOME = 0x91;
const uint8_t CODE_RESTORE_DEFAULTS = 0x92;
const uint8_t CODE_SET_HOME_PARAMS = 0x94;
const uint8_t CODE_SET_POSITION_THRESHOLD = 0x95;
const uint8_t CODE_SET_HEARTBEAT_TIME = 0x98;
const uint8_t CODE_SET_PORT_MODE = 0x9F;
const uint8_t CODE_SET_LIMIT_REMAP = 0x9E;
const uint8_t CODE_SINGLE_ZERO_MODE = 0x9A;

// ================= Read / write parameter blocks =================
const uint8_t CODE_WRITE_ALL_PARAMS = 0x46;

// ================= IAP / system control =================
const uint8_t CODE_IAP_CONTROL = 0x50;

// ================= Motion commands =================
const uint8_t CODE_MOTOR_ENABLE_STATE = 0xF3;
const uint8_t CODE_SPEED_MODE_RUN = 0xF6;
const uint8_t CODE_EMERGENCY_STOP = 0xF7;

// ================= Multi-motor / sync =================
const uint8_t CODE_POSITION_MODE = 0xFD;
const uint8_t CODE_LONG_FRAME = 0xFC;