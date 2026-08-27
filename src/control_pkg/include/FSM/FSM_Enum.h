#ifndef FSM_ENUM_H
#define FSM_ENUM_H

enum  class FSMStateName{
    INVALID,
    DETECT,
    NAV_TO,
    COLLECT,
    INSPECT,
};

enum class FSMMode{
    NORMAL,
    CHANGE
};

enum class DetectMode{
    NAV,
    DETECT
};

#endif

