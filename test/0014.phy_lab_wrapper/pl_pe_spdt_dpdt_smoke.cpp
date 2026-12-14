#include <phy_engine/phy_lab_wrapper/pe_sim.h>

#include "../../src/dll_main.cpp"

#include <cassert>
#include <cmath>

namespace
{
    void connect_resistor(phy_engine::phy_lab_wrapper::experiment& ex, std::string const& source, int source_pin,
                          std::string const& resistor, std::string const& ground)
    {
        ex.connect(source, source_pin, resistor, 0);
        ex.connect(resistor, 1, ground, 0);
    }

    double resistor_voltage(phy_engine::phy_lab_wrapper::experiment& ex, std::string const& id)
    {
        return ex.get_element(id).data()["Statistics"].value("电压", 0.0);
    }
}

int main()
{
    using namespace phy_engine::phy_lab_wrapper;

    auto ex = experiment::create(experiment_type::circuit);
    ex.entitle("pl_pe_spdt_dpdt_smoke");

    auto ground = ex.add_circuit_element("Ground Component", position{0.0, 0.0, 0.0});
    auto source1 = ex.add_circuit_element("Battery Source", position{0.0, 1.0, 0.0});
    auto spdt = ex.add_circuit_element("SPDT Switch", position{1.0, 1.0, 0.0});
    auto spdt_no_load = ex.add_circuit_element("Resistor", position{2.0, 1.0, 0.0});
    auto spdt_nc_load = ex.add_circuit_element("Resistor", position{2.0, 2.0, 0.0});

    auto source2 = ex.add_circuit_element("Battery Source", position{0.0, 4.0, 0.0});
    auto dpdt = ex.add_circuit_element("DPDT Switch", position{1.0, 4.0, 0.0});
    auto dpdt_no_load1 = ex.add_circuit_element("Resistor", position{2.0, 4.0, 0.0});
    auto dpdt_nc_load1 = ex.add_circuit_element("Resistor", position{2.0, 5.0, 0.0});
    auto dpdt_no_load2 = ex.add_circuit_element("Resistor", position{3.0, 4.0, 0.0});
    auto dpdt_nc_load2 = ex.add_circuit_element("Resistor", position{3.0, 5.0, 0.0});

    ex.get_element(spdt).data()["Properties"]["开关"] = 0;
    ex.get_element(dpdt).data()["Properties"]["开关"] = 0;
    for (auto id : {source1, source2})
    {
        ex.get_element(id).data()["Properties"]["电压"] = 5.0;
        ex.connect(id, 1, ground, 0);
    }
    for (auto id : {spdt_no_load, spdt_nc_load, dpdt_no_load1, dpdt_nc_load1, dpdt_no_load2, dpdt_nc_load2})
    {
        ex.get_element(id).data()["Properties"]["电阻"] = 1000.0;
    }
    ex.connect(source1, 0, spdt, 1);
    connect_resistor(ex, spdt, 0, spdt_no_load, ground);
    connect_resistor(ex, spdt, 2, spdt_nc_load, ground);

    ex.connect(source2, 0, dpdt, 1);
    ex.connect(source2, 0, dpdt, 4);
    connect_resistor(ex, dpdt, 0, dpdt_no_load1, ground);
    connect_resistor(ex, dpdt, 2, dpdt_nc_load1, ground);
    connect_resistor(ex, dpdt, 3, dpdt_no_load2, ground);
    connect_resistor(ex, dpdt, 5, dpdt_nc_load2, ground);

    auto c = pe::circuit::build_from(ex);
    c.set_analyze_type(PHY_ENGINE_ANALYZE_DC);
    auto solve = [&] {
        c.sync_inputs_from_pl(ex);
        c.analyze();
        c.write_back_to_pl(ex, c.sample_now());
    };

    solve();
    assert(std::abs(resistor_voltage(ex, spdt_no_load)) < 1e-6);
    assert(std::abs(resistor_voltage(ex, spdt_nc_load)) < 1e-6);
    assert(std::abs(resistor_voltage(ex, dpdt_no_load1)) < 1e-6);
    assert(std::abs(resistor_voltage(ex, dpdt_nc_load1)) < 1e-6);
    assert(std::abs(resistor_voltage(ex, dpdt_no_load2)) < 1e-6);
    assert(std::abs(resistor_voltage(ex, dpdt_nc_load2)) < 1e-6);

    ex.get_element(spdt).data()["Properties"]["开关"] = 1;
    ex.get_element(dpdt).data()["Properties"]["开关"] = 1;
    solve();
    assert(std::abs(resistor_voltage(ex, spdt_no_load) - 5.0) < 1e-6);
    assert(std::abs(resistor_voltage(ex, spdt_nc_load)) < 1e-6);
    assert(std::abs(resistor_voltage(ex, dpdt_no_load1) - 5.0) < 1e-6);
    assert(std::abs(resistor_voltage(ex, dpdt_nc_load1)) < 1e-6);
    assert(std::abs(resistor_voltage(ex, dpdt_no_load2) - 5.0) < 1e-6);
    assert(std::abs(resistor_voltage(ex, dpdt_nc_load2)) < 1e-6);

    ex.get_element(spdt).data()["Properties"]["开关"] = 2;
    ex.get_element(dpdt).data()["Properties"]["开关"] = 2;
    solve();
    assert(std::abs(resistor_voltage(ex, spdt_no_load)) < 1e-6);
    assert(std::abs(resistor_voltage(ex, spdt_nc_load) - 5.0) < 1e-6);
    assert(std::abs(resistor_voltage(ex, dpdt_no_load1)) < 1e-6);
    assert(std::abs(resistor_voltage(ex, dpdt_nc_load1) - 5.0) < 1e-6);
    assert(std::abs(resistor_voltage(ex, dpdt_no_load2)) < 1e-6);
    assert(std::abs(resistor_voltage(ex, dpdt_nc_load2) - 5.0) < 1e-6);
}
