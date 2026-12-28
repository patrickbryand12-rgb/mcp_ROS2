// Live SCANeR source. UNTESTED on this PC: the SCANeR Studio 1.9 API is not
// installed here. The calls and their order are copied from main() of
// Motion Interface.cpp 1.9. Build with -DMCA_WITH_SCANER and point the include
// and library paths at C:\OKTAL\SCANeRstudio_1.9\APIs (see build.bat).
#include "mca/io.h"

#ifdef MCA_WITH_SCANER

#include "ScanerAPI/scanerAPI_DLL_C.h"
#include "scanerAPI/scanerAPI_DLL_Enums.h"
#include "scanerAPI/ScanerAPImessagesShm.h"
#include "scanerAPI/ScanerAPImessagesNetwork.h"

namespace mca {
namespace {

class ScanerSource : public InputSource {
public:
    ScanerSource(int argc, char** argv) {
        Process_Init(argc, argv);
        ch73_ = Com_declareInputData(NETWORK_IUSER_EXPORTCHANNEL, 73);
        ch74_ = Com_declareInputData(NETWORK_IUSER_EXPORTCHANNEL, 74);
        ch76_ = Com_declareInputData(NETWORK_IUSER_EXPORTCHANNEL, 76);
        ch77_ = Com_declareInputData(NETWORK_IUSER_EXPORTCHANNEL, 77);
        ch78_ = Com_declareInputData(NETWORK_IUSER_EXPORTCHANNEL, 78);
        ch79_ = Com_declareInputData(NETWORK_IUSER_EXPORTCHANNEL, 79);
        ch80_ = Com_declareInputData(NETWORK_IUSER_EXPORTCHANNEL, 80);
    }
    bool next(Inputs& in) override {
        if (status_ == PS_DEAD) return false;
        Process_Wait();
        Process_Run();
        status_ = Process_GetState();
        // Original: the loop body (second half) still runs in the cycle in which the
        // state becomes PS_DEAD, with the old values -> valid = false, return true once.
        in.valid = (status_ == 5);  // 5 == PS_RUNNING
        if (in.valid) {
            Com_updateInputs(UT_AllData);
            in.accel_x_pitch = Com_getFloatData(ch73_, "val");
            in.accel_y_roll = Com_getFloatData(ch74_, "val");
            in.angvel_yaw = Com_getFloatData(ch78_, "val");
            in.angle_roll = Com_getFloatData(ch79_, "val");
            in.angle_pitch = Com_getFloatData(ch80_, "val");
            in.angvel_roll = Com_getFloatData(ch76_, "val");
            in.angvel_pitch = Com_getFloatData(ch77_, "val");
        }
        return true;
    }
    std::string describe() const override { return "SCANeR Studio export channels 73-80"; }

private:
    DataInterface *ch73_, *ch74_, *ch76_, *ch77_, *ch78_, *ch79_, *ch80_;
    APIProcessState status_ = PS_DAEMON;
};

}  // namespace

std::unique_ptr<InputSource> make_scaner_source(int argc, char** argv, std::string&) {
    return std::unique_ptr<InputSource>(new ScanerSource(argc, argv));
}

}  // namespace mca

#else  // !MCA_WITH_SCANER

namespace mca {
std::unique_ptr<InputSource> make_scaner_source(int, char**, std::string& error) {
    error = "this build has no SCANeR support (rebuild with -DMCA_WITH_SCANER)";
    return nullptr;
}
}  // namespace mca

#endif
