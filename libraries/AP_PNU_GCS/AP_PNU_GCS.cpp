#include "AP_PNU_GCS.h"

#include <AP_HAL/AP_HAL.h>

AP_PNU_GCS *AP_PNU_GCS::_singleton;

const AP_Param::GroupInfo AP_PNU_GCS::var_info[] = {

    // @Param: GCS_COMPAT
    // @DisplayName: PNU ground station compatibility mode
    // @Description: Suppresses FC to GCS telemetry for a ground station that cannot parse unknown MAVLink message ids. 0 transmits everything this firmware defines and is the normal setting. 1 suppresses TM50 (51050 SAR status), TM60 (51060 ECU mode status) and TM61 (51061 ECU energy status), the three added since FC V5.1.0. 2 suppresses every PNU-specific message - TM1, TM2, TM3, TM5, TM50, TM60 and TM61 - for a standard MAVLink ground station such as Mission Planner, which has no PNU dialect and counts each unparseable frame as a lost packet rather than ignoring it. This controls TRANSMISSION ONLY: CAN polling, ECU decoding, engine commands, the engine start interlock, the ENERGYCFG transaction, gimbal homing and every dataflash record are unchanged at every setting. TM5 is additionally gated on AVOID_ENABLE at all settings. Values of 3 and above are undefined and behave as 0.
    // @Values: 0:Normal - all messages transmitted,1:Legacy GCS - suppress TM50 TM60 TM61,2:Standard MAVLink GCS - suppress all PNU messages
    // @User: Standard
    AP_GROUPINFO("GCS_COMPAT", 1, AP_PNU_GCS, _gcs_compat, AP_PNU_GCS::COMPAT_NORMAL),

    AP_GROUPEND
};

AP_PNU_GCS::AP_PNU_GCS()
{
    AP_Param::setup_object_defaults(this, var_info);

    if (_singleton != nullptr) {
        AP_HAL::panic("AP_PNU_GCS must be singleton");
    }
    _singleton = this;
}

namespace AP {

AP_PNU_GCS *pnu_gcs()
{
    return AP_PNU_GCS::get_singleton();
}

}
