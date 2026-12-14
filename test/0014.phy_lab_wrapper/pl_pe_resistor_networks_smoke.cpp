#include <phy_engine/phy_lab_wrapper/pe_sim.h>

#include "../../src/dll_main.cpp"

#include <cassert>
#include <cmath>

int main()
{
    using namespace phy_engine::phy_lab_wrapper;

    auto ex = experiment::create(experiment_type::circuit);
    ex.entitle("pl_pe_resistor_networks_smoke");

    auto ground = ex.add_circuit_element("Ground Component", position{0.0, 0.0, 0.0});
    auto source = ex.add_circuit_element("Battery Source", position{0.0, 1.0, 0.0});
    ex.get_element(source).data()["Properties"]["电压"] = 5.0;
    ex.connect(source, 1, ground, 0);

    auto joystick = ex.add_circuit_element("Analog Joystick", position{1.0, 1.0, 0.0});
    ex.get_element(joystick).data()["Properties"]["额定电阻"] = 10000.0;
    ex.connect(source, 0, joystick, 0);
    ex.connect(joystick, 2, ground, 0);
    ex.connect(joystick, 3, ground, 0);
    ex.connect(joystick, 5, ground, 0);

    auto joystick_load = ex.add_circuit_element("Resistor", position{2.0, 1.0, 0.0});
    ex.get_element(joystick_load).data()["Properties"]["电阻"] = 1e9;
    ex.connect(joystick, 1, joystick_load, 0);
    ex.connect(joystick_load, 1, ground, 0);

    auto rheostat = ex.add_circuit_element("Slide Rheostat", position{1.0, 3.0, 0.0});
    auto& rheostat_properties = ex.get_element(rheostat).data()["Properties"];
    rheostat_properties["额定电阻"] = 10000.0;
    rheostat_properties["滑块位置"] = 0.5;
    ex.connect(source, 0, rheostat, 0);
    ex.connect(rheostat, 1, ground, 0);
    auto rheostat_load = ex.add_circuit_element("Resistor", position{2.0, 3.0, 0.0});
    ex.get_element(rheostat_load).data()["Properties"]["电阻"] = 1e9;
    ex.connect(rheostat, 3, rheostat_load, 0);
    ex.connect(rheostat_load, 1, ground, 0);

    auto c = pe::circuit::build_from(ex);
    c.set_analyze_type(PHY_ENGINE_ANALYZE_DC);
    c.analyze();
    c.write_back_to_pl(ex, c.sample_now());

    auto const joystick_voltage = ex.get_element(joystick_load).data()["Statistics"].value("电压", 0.0);
    auto const rheostat_voltage = ex.get_element(rheostat_load).data()["Statistics"].value("电压", 0.0);
    assert(std::abs(joystick_voltage - 2.5) < 1e-4);
    assert(std::abs(rheostat_voltage - 2.5) < 1e-4);
}
