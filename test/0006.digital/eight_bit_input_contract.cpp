#include <cstdint>
#include <limits>

#include <phy_engine/model/models/digital/logical/eight_bit_input.h>
#include <phy_engine/circuits/circuit.h>

namespace
{
    using ::phy_engine::digital::digital_node_update_table;
    using ::phy_engine::model::EIGHT_BIT_INPUT;
    using ::phy_engine::model::digital_node_statement_t;
    using ::phy_engine::model::node_t;
    using ::phy_engine::model::variant;
    using ::phy_engine::model::variant_type;

    constexpr ::phy_engine::model::digital_update_method_t before_clk =
        ::phy_engine::model::digital_update_method_t::before_all_clk;
    constexpr ::phy_engine::model::digital_update_method_t settle =
        ::phy_engine::model::digital_update_method_t::update_table;

    ::std::size_t drive_count(::phy_engine::digital::need_operate_analog_node_t const& drives)
    {
        return (drives.need_to_operate_analog_node != nullptr ? 1u : 0u) + drives.additional_drive_count;
    }

    ::phy_engine::digital::need_operate_analog_node_t::additional_drive_t const& drive_at(
        ::phy_engine::digital::need_operate_analog_node_t const& drives, ::std::size_t index)
    {
        return drives.additional_drives[index - 1];
    }
}

int main()
{
    EIGHT_BIT_INPUT input{.value = 0xFF};
    node_t digital_nodes[8]{};
    digital_node_update_table table{};
    for(int pin = 0; pin < 8; ++pin)
    {
        digital_nodes[pin].node_information.dn.state = digital_node_statement_t::X;
        input.pins[pin].nodes = &digital_nodes[pin];
    }

    auto initial = ::phy_engine::model::update_digital_clk_define(
        ::phy_engine::model::model_reserve_type<EIGHT_BIT_INPUT>, input, table, 0.0, before_clk);
    if(initial.need_to_operate_analog_node != nullptr || drive_count(initial) != 0 || table.tables.size() != 8) { return 1; }
    for(auto const& node: digital_nodes)
    {
        if(node.node_information.dn.state != digital_node_statement_t::H) { return 2; }
    }

    table.tables.clear();
    auto settle_result = ::phy_engine::model::update_digital_clk_define(
        ::phy_engine::model::model_reserve_type<EIGHT_BIT_INPUT>, input, table, 0.0, settle);
    if(drive_count(settle_result) != 0 || !table.tables.empty()) { return 3; }

    variant vi{};
    vi.type = variant_type::d;
    vi.d = -1.0;
    if(::phy_engine::model::set_attribute_define(::phy_engine::model::model_reserve_type<EIGHT_BIT_INPUT>, input, 0, vi)) { return 4; }
    vi.d = 256.0;
    if(::phy_engine::model::set_attribute_define(::phy_engine::model::model_reserve_type<EIGHT_BIT_INPUT>, input, 0, vi)) { return 5; }
    vi.d = ::std::numeric_limits<double>::quiet_NaN();
    if(::phy_engine::model::set_attribute_define(::phy_engine::model::model_reserve_type<EIGHT_BIT_INPUT>, input, 0, vi)) { return 6; }
    vi.d = 255.0;
    if(!::phy_engine::model::set_attribute_define(::phy_engine::model::model_reserve_type<EIGHT_BIT_INPUT>, input, 0, vi) || input.value != 255) { return 7; }

    EIGHT_BIT_INPUT analog_input{.value = 0xA5};
    node_t analog_nodes[8]{};
    digital_node_update_table analog_table{};
    for(int pin = 0; pin < 8; ++pin)
    {
        analog_nodes[pin].num_of_analog_node = 1;
        analog_input.pins[pin].nodes = &analog_nodes[pin];
    }
    auto analog_drives = ::phy_engine::model::update_digital_clk_define(
        ::phy_engine::model::model_reserve_type<EIGHT_BIT_INPUT>, analog_input, analog_table, 0.0, before_clk);
    if(drive_count(analog_drives) != 8) { return 8; }
    for(::std::size_t pin{}; pin < 8; ++pin)
    {
        auto const expected = ((0xA5u >> (7u - static_cast<unsigned>(pin))) & 1u) ? analog_input.Hl : analog_input.Ll;
        auto const node = pin == 0 ? analog_drives.need_to_operate_analog_node : drive_at(analog_drives, pin).node;
        auto const voltage = pin == 0 ? analog_drives.voltage : drive_at(analog_drives, pin).voltage;
        if(node != &analog_nodes[pin] || voltage != expected) { return 9; }
    }

    auto duplicate = ::phy_engine::model::update_digital_clk_define(
        ::phy_engine::model::model_reserve_type<EIGHT_BIT_INPUT>, analog_input, analog_table, 0.0, settle);
    if(drive_count(duplicate) != 0) { return 10; }

    ::phy_engine::circult circuit{};
    circuit.queue_digital_analog_outputs(analog_drives);
    if(circuit.digital_out.size() != 8 || circuit.digital_analog_conflict) { return 11; }
    for(::std::size_t pin{}; pin < 8; ++pin)
    {
        if(circuit.digital_out.index_unchecked(pin).node != &analog_nodes[pin]) { return 12; }
    }

    EIGHT_BIT_INPUT joined_input{.value = 0xC0};
    joined_input.pins[0].nodes = &analog_nodes[0];
    joined_input.pins[1].nodes = &analog_nodes[0];
    auto joined = ::phy_engine::model::update_digital_clk_define(
        ::phy_engine::model::model_reserve_type<EIGHT_BIT_INPUT>, joined_input, analog_table, 0.0, before_clk);
    circuit.digital_out.clear();
    circuit.queue_digital_analog_outputs(joined);
    if(circuit.digital_out.size() != 1 || circuit.digital_analog_conflict) { return 13; }

    joined_input.value = 0x80;  // b7 and b6 now demand opposite voltages on the same node.
    auto conflicting = ::phy_engine::model::update_digital_clk_define(
        ::phy_engine::model::model_reserve_type<EIGHT_BIT_INPUT>, joined_input, analog_table, 0.0, before_clk);
    circuit.digital_out.clear();
    circuit.queue_digital_analog_outputs(conflicting);
    if(circuit.digital_out.size() != 1 || !circuit.digital_analog_conflict || circuit.solve_once()) { return 14; }
    return 0;
}
