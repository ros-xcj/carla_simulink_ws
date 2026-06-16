#include"planning/common.hpp"
#include"planning/reference_line.hpp"

class FrenetConverter {
    public:
        FrenetConverter();
        Frenet_frame_point Transfrom_to_frenet(const vehicleState& ego);


    private:

};