#include <phy_engine/phy_lab_wrapper/pe_sim.h>

#include "../../src/dll_main.cpp"

#include <cassert>
#include <limits>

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

    auto input_data = ex.get_element(input8).data();
    for(double value : {0.0, 255.0})
    {
        input_data["Properties"]["十进制"] = value;
        if(!pe::detail::to_phy_engine_code_and_props_ec(input_data)) { return 1; }
    }
    for(double value : {-1.0, 256.0, std::numeric_limits<double>::quiet_NaN()})
    {
        input_data["Properties"]["十进制"] = value;
        if(pe::detail::to_phy_engine_code_and_props_ec(input_data)) { return 2; }
    }

    auto expect_c_factory_reject = [](int code, double property) -> bool
    {
        std::size_t* vec_pos{};
        std::size_t* chunk_pos{};
        std::size_t comp_size{};
        int element = code;
        return create_circuit(&element, 1, nullptr, 0, &property, &vec_pos, &chunk_pos, &comp_size) == nullptr;
    };
    auto const nan = std::numeric_limits<double>::quiet_NaN();
    if(!expect_c_factory_reject(PHY_ENGINE_E_SWITCH_SPDT, nan) || !expect_c_factory_reject(PHY_ENGINE_E_SWITCH_DPDT, nan) ||
       !expect_c_factory_reject(PHY_ENGINE_E_DIGITAL_EIGHT_BIT_INPUT, nan) || !expect_c_factory_reject(PHY_ENGINE_E_DIGITAL_EIGHT_BIT_INPUT, -1.0) ||
       !expect_c_factory_reject(PHY_ENGINE_E_DIGITAL_EIGHT_BIT_INPUT, 256.0)) { return 5; }

    auto switch_data = ex.get_element(schmitt).data();
    switch_data["ModelID"] = "SPDT Switch";
    switch_data["Properties"]["开关"] = nan;
    if(pe::detail::to_phy_engine_code_and_props_ec(switch_data)) { return 3; }
    switch_data["ModelID"] = "DPDT Switch";
    if(pe::detail::to_phy_engine_code_and_props_ec(switch_data)) { return 4; }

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

    for(double value : {-1.0, 256.0, std::numeric_limits<double>::quiet_NaN()})
    {
        ex.get_element(input8).data()["Properties"]["十进制"] = value;
        if(c.sync_inputs_from_pl_ec(ex)) { return 5; }
    }
    ex.get_element(input8).data()["Properties"]["十进制"] = 0xA5;

    ex.get_element(schmitt_input).data()["Properties"]["开关"] = 1;
    tick();
    assert(ex.get_element(display8).data()["Statistics"].value("十进制", 0) == 0xA5);
    assert(ex.get_element(schmitt_output).data()["Properties"].value("状态", 0.0) == 1.0);

    ex.get_element(input8).data()["Properties"]["十进制"] = 0x3C;
    ex.get_element(schmitt_input).data()["Properties"]["开关"] = 0;
    tick();
    assert(ex.get_element(display8).data()["Statistics"].value("十进制", 0) == 0x3C);
    assert(ex.get_element(schmitt_output).data()["Properties"].value("状态", 0.0) == 0.0);

    auto check_analog_display = [](double source_voltage, int expected_value) -> bool
    {
        auto mixed = experiment::create(experiment_type::circuit);
        auto ground = mixed.add_circuit_element("Ground Component", position{0.0, 0.0, 0.0});
        auto source = mixed.add_circuit_element("Battery Source", position{0.0, 1.0, 0.0});
        auto display = mixed.add_circuit_element("8bit Display", position{1.0, 0.0, 0.0});
        mixed.get_element(source).data()["Properties"]["电压"] = source_voltage;
        mixed.connect(source, 0, display, 0);  // b7 is analog-driven
        mixed.connect(source, 1, ground, 0);

        auto mixed_circuit = pe::circuit::build_from(mixed);
        mixed_circuit.set_analyze_type(PHY_ENGINE_ANALYZE_DC);
        if(!mixed_circuit.analyze_ec()) { return false; }
        auto digital_sample = mixed_circuit.sample_now_digital_state();
        if(digital_sample.pin_digital.size() < 8 || digital_sample.pin_digital[digital_sample.pin_digital.size() - 8] != PHY_ENGINE_D_X) { return false; }
        auto write_status = mixed_circuit.write_back_to_pl_ec(mixed, digital_sample);
        if(!write_status) { return false; }

        auto const& stats = mixed.get_element(display).data()["Statistics"];
        auto const bit = (expected_value & 0x80) != 0 ? 1 : 0;
        return stats.value("十进制", -1) == expected_value && stats.value("0", -1) == bit;
    };

    if(!check_analog_display(5.0, 0x80)) { return 6; }
    if(!check_analog_display(2.5, 0)) { return 7; }
}
