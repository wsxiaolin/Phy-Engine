#include <phy_engine/phy_lab_wrapper/pe_sim.h>

#include "../../src/dll_main.cpp"

#include <cassert>

int main()
{
    using namespace phy_engine::phy_lab_wrapper;

    auto ex = experiment::create(experiment_type::circuit);
    ex.entitle("pl_pe_digital_components_smoke");

    auto input8 = ex.add_circuit_element("8bit Input", position{0.0, 0.0, 0.0});
    auto display8 = ex.add_circuit_element("8bit Display", position{1.0, 0.0, 0.0});
    ex.get_element(input8).data()["Properties"]["十进制"] = 0xA5;

    auto schmitt_input = ex.add_circuit_element("Logic Input", position{0.0, 1.0, 0.0});
    auto schmitt = ex.add_circuit_element("Schmitt Trigger", position{1.0, 1.0, 0.0});
    auto schmitt_output = ex.add_circuit_element("Logic Output", position{2.0, 1.0, 0.0});
    auto& schmitt_properties = ex.get_element(schmitt).data()["Properties"];
    schmitt_properties["负向阈值"] = 1.0;
    schmitt_properties["正向阈值"] = 2.0;
    schmitt_properties["工作模式"] = 0;
    schmitt_properties["低电准位"] = 0.0;
    schmitt_properties["高电准位"] = 5.0;

    for (int pin = 0; pin < 8; ++pin)
    {
        ex.connect(input8, pin, display8, pin);
    }
    ex.connect(schmitt_input, 0, schmitt, 0);
    ex.connect(schmitt, 1, schmitt_output, 0);

    auto c = pe::circuit::build_from(ex);
    assert(c.comp_size() == 5);
    c.set_analyze_type(PHY_ENGINE_ANALYZE_TR);
    c.set_tr(1e-9, 1e-9);
    c.analyze();

    auto tick = [&] {
        c.sync_inputs_from_pl(ex);
        c.digital_clk();
        c.write_back_now_to_pl(ex);
    };

    ex.get_element(schmitt_input).data()["Properties"]["开关"] = 1;
    tick();
    assert(ex.get_element(display8).data()["Statistics"].value("十进制", 0) == 0xA5);
    assert(ex.get_element(schmitt_output).data()["Properties"].value("状态", 0.0) == 1.0);

    ex.get_element(input8).data()["Properties"]["十进制"] = 0x3C;
    ex.get_element(schmitt_input).data()["Properties"]["开关"] = 0;
    tick();
    assert(ex.get_element(display8).data()["Statistics"].value("十进制", 0) == 0x3C);
    assert(ex.get_element(schmitt_output).data()["Properties"].value("状态", 0.0) == 0.0);
}
