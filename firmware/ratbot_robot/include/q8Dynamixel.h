/*
  q8Dynamixel.h - Wrapper for the Robotis Dynamixel2Arduino library.
  Created by Eric Wu, April 21st, 2024.
  Released into the public domain.
*/
#ifndef q8Dynamixel_h
#define q8Dynamixel_h

#include <Arduino.h>
#include <Dynamixel2Arduino.h>
#include "jointTrim.h"

using namespace ControlTableItem;

class q8Dynamixel
{
  public:
    q8Dynamixel(Dynamixel2Arduino& dxl);
    void begin();
    bool checkComms(uint8_t ID);
    bool commStart();
    uint16_t checkBattery();
    void enableTorque();
    void disableTorque();
    void toggleTorque(bool flag);
    void resetTorqueState();  // Reset internal torque flag without changing hardware state
    void setOpMode();
    void setProfile(uint16_t dur);
    void setGain(uint16_t p_gain);
    // Position P gain kept on the leg servos (special command 12), for a table
    // made at another gain. Clamped to [P_GAIN_DEFAULT, P_GAIN_MAX]; every
    // later profile change writes it too. Torque off and recover() go back to
    // P_GAIN_DEFAULT. Returns the bit mask of servos that confirmed it.
    uint16_t applyGain(int32_t p_gain);
    static const uint16_t P_GAIN_DEFAULT = 400;
    static const uint16_t P_GAIN_MAX = 800;
    void moveSingle(int32_t val);
    void bulkWrite(int32_t values[8]);
    // 3D control (control3d.cpp): goals in wire degrees, and the goals last written, in wire degrees. False before
    // the first goal and after torque off, when the legs are wherever they fell. The goals are clamped to the
    // symmetry calibration's gait range (jointTrim.h); lastGoalDeg gives them back clamped.
    void writeDegrees(const float deg[8]);
    bool lastGoalDeg(float deg[8]) const;
    // Symmetry calibration (jointTrim.h): its offsets go on every leg goal written from then on and come off the
    // positions syncRead reports. Set only with torque off: a held leg would jump by its offset.
    void setTrim(const JointTrim::Trim& trim);
    const JointTrim::Trim& trim() const { return _trim; }
    bool torqueRequested() const { return _torqueFlag; }
    uint16_t* syncRead();
    void jump();
    uint8_t reportFaults();
    void recover();
    uint8_t parseData(const char* myData);
    // While a leg probe owns the servo bus, parseData serves only battery and
    // abort requests; every other packet is dropped without touching the bus.
    void lockMotion(bool locked) { _motionLocked = locked; }
    bool motionLocked() const { return _motionLocked; }
    // While 3D control drives the legs, parseData serves only its stick packets
    // (13), battery, the head (10) and a torque-off request (returns 14);
    // every other packet is dropped without touching the bus.
    void setJoystick(bool on) { _joystick = on; }
    bool joystick() const { return _joystick; }
    // Command 13's fields: stick x, stick y (-1..1), sequence, mode.
    const float* stickFields() const { return _stickFields; }
    const float* probeExcursion() const { return _probeExcursion; }
    int32_t probePwm() const { return _probePwm; }
    int32_t capPwm() const { return _capPwm; }
    int32_t gainRequest() const { return _gainRequest; }
    uint16_t pGain() const { return _pGain; }
    float headDeg() const { return _headDeg; }
    uint32_t headMs() const { return _headMs; }
    // Command 7's 11th field: 1 starts the leg probe from the pose the legs hold (legProbe.h).
    bool probeFromHold() const { return _probeFromHold; }
    // Command 15's eight values and what they are (JointTrim::Kind).
    const float* trimValues() const { return _trimValues; }
    uint8_t trimKind() const { return _trimKind; }

  private:
    Dynamixel2Arduino& _dxl; // Member variable to store the object of Dynamixel2Arduino

    const uint8_t BROADCAST_ID = 254;
    const uint16_t SR_START_ADDR = 126; //Present current, then velocity and position
    const uint16_t SR_ADDR_LEN = 10;
    const uint16_t SW_START_ADDR = 116; //Goal position
    const uint16_t SW_ADDR_LEN = 4;

    uint32_t _baudrate = 1000000;
    float _protocolVersion = 2.0;
    static const uint8_t _idCount = 8;
    const uint8_t _DXL[_idCount] = {11, 12, 13, 14, 15, 16, 17, 18};
    const uint8_t _directionPin = 8;
    static const uint16_t _user_pkt_buf_cap = 128;
    uint8_t _user_pkt_buf[_user_pkt_buf_cap];
    const int16_t _zeroOffset = 4096;
    const uint8_t _gearRatio = 1;
    int32_t _posArray[8];
    uint16_t _profile = 0;
    uint16_t _prevProfile = 0;
    bool _profileValid = false;
    uint32_t _lastProfileAttempt = 0;
    // 5 ms left no margin for bus contention; the library default is 100 ms.
    static const uint32_t _writeTimeout = 20;
    bool writeVerified(uint8_t item, uint8_t id, int32_t value);
    bool _torqueFlag = false;
    bool _prevTorqueFlag = false;
    uint8_t _specialCmd = 0;
    volatile bool _motionLocked = false;
    volatile bool _joystick = false;
    float _stickFields[6] = {0};   // command 13: left stick, sequence, mode, right stick
    bool _goalValid = false;
    float _probeExcursion[8] = {0};
    int32_t _probePwm = 0;
    int32_t _capPwm = 0;
    int32_t _gainRequest = 0;
    uint16_t _pGain = P_GAIN_DEFAULT;
    float _headDeg = 0;
    uint32_t _headMs = 0;
    bool _probeFromHold = false;
    float _trimValues[8] = {0};
    uint8_t _trimKind = 0;
    JointTrim::Trim _trim;
    int32_t _deg2Dxl(float deg);
    int32_t _jointToDxl(int joint, float model);   // a leg goal in model degrees, offset applied
    float _dxl2Deg(int32_t dxlRaw);
    void expandArrays();
    const float _idlePos[2]   = {30, 150};
    int32_t _idleArray[8];
    const float _jumpLow[2]   = {-40, 220};
    int32_t _lowArray[8];
    const float _jumpHigh[2] = {90, 90};
    int32_t _highArray[8];
    const float _jumpRest[2]  = {30, 150};
    int32_t _restArray[8];

    // Struct definitions for br (bulk read) and bw (bulk write)
    struct br_data_xel{
      int32_t present_position;
    } __attribute__((packed));
    struct bw_data_xel{
      int32_t goal_position;
    } __attribute__((packed));

    // Struct definitions for sr (sync read) and sw (sync write)
    typedef struct sr_data{
      int16_t present_current;
      int32_t present_velocity;
      int32_t present_position;
    } __attribute__((packed)) sr_data_t;
    typedef struct sw_data{
      int32_t goal_position;
    } __attribute__((packed)) sw_data_t;

    struct br_data_xel _br_data_xel[_idCount];
    DYNAMIXEL::InfoBulkReadInst_t _br_infos;
    DYNAMIXEL::XELInfoBulkRead_t _info_xels_br[_idCount];
    struct bw_data_xel _bw_data_xel[_idCount]; 
    DYNAMIXEL::InfoBulkWriteInst_t _bw_infos;
    DYNAMIXEL::XELInfoBulkWrite_t _info_xels_bw[_idCount];

    sr_data_t _sr_data[_idCount];
    DYNAMIXEL::InfoSyncReadInst_t _sr_infos;
    DYNAMIXEL::XELInfoSyncRead_t _info_xels_sr[_idCount];
    sw_data_t _sw_data[_idCount];
    DYNAMIXEL::InfoSyncWriteInst_t _sw_infos;
    DYNAMIXEL::XELInfoSyncWrite_t _info_xels_sw[_idCount];
};

#endif
