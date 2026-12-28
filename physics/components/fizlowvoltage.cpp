/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// One LowVoltage table, built off-line so an invalid row cannot install a partial circuit.
#include "physics/components/lowvoltage.h"
#include "utilities/Logs.h"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <format>
#include <map>
#include <stdexcept>
#include <string_view>
#include <utility>

namespace physics
{
namespace
{
using Text = std::string_view;
using Circuit = LowVoltageCircuit;
using Bus = Circuit::Bus;
using Id = Circuit::BranchId;
using Device = LowVoltageSupply::Device;

void require(bool ok, Text message)
{
	if (!ok)
		throw std::invalid_argument(std::string{message});
}

Text take(Text &rest, Text separators)
{
	auto const end{rest.find_first_of(separators)};
	auto const value{rest.substr(0, end)};
	rest = end == Text::npos ? Text{} : rest.substr(end + 1);
	return value;
}

template<class T>
T number(Text value, Text key)
{
	require(!value.empty(), std::format("empty {}", key));
	T result{};
	auto const [end, error]{std::from_chars(value.data(), value.data() + value.size(), result)};
	require(error == std::errc{} && end == value.data() + value.size() && std::isfinite(result),
	        std::format("invalid {}={}", key, value));
	return result;
}

template<class T>
T const &lookup(std::map<Text, T> const &items, Text key)
{
	auto const it{items.find(key)};
	require(it != items.end(), std::format("unknown name '{}'", key));
	return it->second;
}

// Consume each key once. A misspelt optional setting must not silently use its default.
struct Fields
{
	Text kind;
	std::map<Text, Text> values;

	explicit Fields(Text line)
	{
		kind = take(line, " \t");
		while (!line.empty())
		{
			auto token{take(line, " \t")};
			if (token.empty())
				continue;
			auto const key{take(token, "=")};
			require(!key.empty() && !token.empty() && token.find('=') == Text::npos,
			        std::format("expected {}=value", key));
			require(values.emplace(key, token).second, std::format("duplicate {}", key));
		}
	}

	Text get(Text key, Text fallback = {})
	{
		auto const entry{values.extract(key)};
		if (!entry.empty())
			return entry.mapped();
		require(!fallback.empty(), std::format("missing {}", key));
		return fallback;
	}

	double real(Text key, Text fallback = {}) { return number<double>(get(key, fallback), key); }
	int integer(Text key, Text fallback = {}) { return number<int>(get(key, fallback), key); }
	bool flag(Text key)
	{
		auto const value{get(key, "No")};
		require(value == "Yes" || value == "No", std::format("{} must be Yes or No", key));
		return value == "Yes";
	}

	Bus bus(Text key = "Bus", Text fallback = "Control")
	{
		static std::map<Text, Bus> const buses{
		    {"Battery", Bus::battery}, {"Control", Bus::control}, {"Converter", Bus::converter},
		    {"Starter", Bus::starter}, {"Auxiliary", Bus::auxiliary}, {"Electronics", Bus::electronics},
		    {"TrainLine", Bus::trainLine}};
		return lookup(buses, get(key, fallback));
	}
};

std::vector<thevenin::OcvPoint> curve(Text points)
{
	std::vector<thevenin::OcvPoint> result;
	require(!points.ends_with(','), "incomplete OCV");
	while (!points.empty())
	{
		auto pair{take(points, ",")};
		auto const soc{number<double>(take(pair, ":"), "OCV state of charge")};
		result.emplace_back(soc, number<double>(pair, "OCV cell voltage"));
	}
	require(thevenin::ValidCurve(result), "invalid OCV curve");
	return result;
}

void alkaline(Fields &f, AlkalineBattery::Config &c)
{
	c.cellCount = f.integer("Cells");
	c.discharge = {{f.real("Rd1"), f.real("Td1")}, {f.real("Rd2"), f.real("Td2")}};
	c.charge = {{f.real("Rc1"), f.real("Tc1")}, {f.real("Rc2"), f.real("Tc2")}};
	c.efficiencyEmpty = f.real("EffEmpty");
	c.efficiencyFull = f.real("EffFull");
	c.selfDischargePerDay = f.real("Leak", "0");
	c.leakageTemperatureSlope = f.real("LeakTemp", "0");
}

Circuit::Battery battery(Fields &f)
{
	auto const model{f.get("Model")};
	Circuit::Battery pack;
	if (model == "LeadAcid")
	{
		auto &c{std::get<AuxiliaryBattery>(pack).config};
		c.sectionCount = 1;
		c.cellsPerSection = f.integer("Cells");
		c.cellPolarizationResistance = f.real("Rp");
		c.timeConstant = f.real("Tau");
		c.chargeEfficiency = f.real("Efficiency");
	}
	else if (model == "NiFe")
		pack.emplace<AuxiliaryBatteryFor<StorageTechnology::nickelIron>>();
	else if (model == "NiCd")
		pack.emplace<AuxiliaryBatteryFor<StorageTechnology::nickelCadmium>>();
	else
		throw std::invalid_argument("Model must be LeadAcid, NiFe or NiCd");

	auto start{BatteryStart::Fixed(f.real("SOC"), f.real("Temp", "20"))};
	start.initialTemperatureC = start.ambientC;
	if (f.values.contains("Ambient"))
		start.ambientC = f.real("Ambient");
	auto const capacity{f.real("CapacitySOH", "1")};
	auto const resistance{f.real("ResistanceSOH", "1")};
	start.capacitySOH = {capacity, capacity};
	start.resistanceSOH = {resistance, resistance};
	std::visit([&f, &start](auto &modelPack) {
		auto &c{modelPack.config};
		if constexpr (requires { c.cellCount; })
			alkaline(f, c);
		c.capacityAh = f.real("Ah");
		c.ocv = curve(f.get("OCV"));
		c.cellOhmicResistance = f.real("R0");
		c.minCellVoltage = f.real("MinV");
		c.maxCellVoltage = f.real("MaxV");
		c.peakCurrent = f.real("PeakA");
		c.chargeCurrent = f.real("ChargeA");
		c.temperatureC = *start.initialTemperatureC;
		c.resistanceTemperatureSlope = f.real("RTemp", "0");
		c.thermal = {f.real("HeatCapacity", "0"), f.real("Conductance", "0"), f.real("ColdSlope", "0")};
		require(modelPack.Initialize(start), "invalid battery parameters or initial condition");
	}, pack);
	return pack;
}

Contactor::Config winding(Fields &f, Text name)
{
	return {f.real("V"), f.real("R"), f.real("L"), f.real("Pickup"), f.real("Dropout"),
	        f.real("Close"), f.real("Open"), f.real("Economizer", "0"), f.real("ContactR", "0"),
	        std::string{name}, f.flag("Starting")};
}

Device device(Text key)
{
	using enum LowVoltageSupply::Device;
	static std::map<Text, Device> const devices{
	    {"Front", frontLight}, {"Rear", rearLight}, {"Compartment", compartment}, {"Cab", cab},
	    {"Instruments", instruments}, {"CA", vigilanceLamp}, {"SHP", shpLamp}, {"WindowHeat", windowHeat},
	    {"HaslerBacklight", hasler}, {"Wipers", wipers}, {"Radio", radioIdle}, {"RadioRx", radioReceive},
	    {"RadioTx", radioTransmit}, {"Security", security}, {"Alarm", securityAlarm}, {"ETCS", etcs}, {"Doors", doors}};
	return lookup(devices, key);
}

std::optional<Id> load(Circuit &net, Fields &f)
{
	auto const bus{f.bus()};
	auto const fuse{f.real("Fuse", "0")};
	auto const type{f.get("Type")};
	if (type == "Resistor")
		return net.AddLoad(bus, f.real("R"), fuse);
	if (type == "Power")
		return net.AddPowerLoad(bus, f.real("W"), f.real("Knee"), fuse);
	if (type == "Current")
		return net.AddCurrentLoad(bus, f.real("A"), f.real("Knee"), fuse);
	if (type == "Bulb")
		return net.AddBulb(bus, {f.real("V"), f.real("W"), f.real("Cold"), f.real("Tau"), f.real("Exponent", "3.4")}, fuse);
	require(type == "Motor", "unknown load type");
	return net.AddMotor(bus, {f.real("V"), f.real("R"), f.real("K"), f.real("J"), f.real("Torque")}, fuse);
}

std::optional<Id> generator(Circuit &net, Fields &f)
{
	auto const fuse{f.real("Fuse", "0")};
	if (f.kind == "Rotary")
	{
		auto const id{net.AddRotaryConverter({f.real("J"), f.real("Drag"), f.real("Km"), f.real("Rm"),
		                                      f.real("Kg"), f.real("Rg"), f.real("V"), f.real("A"),
		                                      f.real("FieldTime"), f.real("Decay"), f.flag("Reverse"), f.real("FieldA", "0")}, fuse)};
		if (id && f.values.contains("Excitation"))
		{
			using enum RotaryConverter::ExcitationFault;
			static std::map<Text, RotaryConverter::ExcitationFault> const faults{
			    {"Low", regulatorLow}, {"High", regulatorHigh}, {"Loss", fieldLoss}};
			require(net.SetExcitationFault(*id, lookup(faults, f.get("Excitation"))), "invalid excitation fault");
		}
		return id;
	}
	using enum Circuit::DriveType;
	static std::map<Text, Circuit::DriveType> const types{
	    {"Diesel", diesel}, {"Axle", axle}, {"Static", staticConverter}, {"DCDC", dcDc}};
	auto const drive{lookup(types, f.get("Drive"))};
	Circuit::SupplyConfig c{drive, f.real("V"), f.real("R"), f.real("A"), f.real("Efficiency"), f.real("CutIn"), f.real("Rated")};
	if (drive == dcDc)
		c.input = f.bus("Input", {});
	return net.AddSupply(f.bus(), c, fuse);
}

Circuit::Position position(Text text)
{
	auto const main{number<int>(take(text, ":"), "position")};
	auto const shunt{number<int>(text, "shunt")};
	require(main >= 0 && shunt >= 0 && (main != 0 || shunt == 0), "invalid controller position");
	return {main, shunt};
}

struct Network
{
	LowVoltageSupply supply;
	Circuit &net{supply.Circuit()};
	std::map<Text, Id> names;
	std::map<Text, Contactor::Config> windings;
	Circuit::Program program;
	bool hasJumpers{};
	bool mainBattery{};

	Contactor::Config coil(Fields &f) const
	{
		auto const name{f.get("Coil")};
		auto config{lookup(windings, name)};
		if (auto const id = f.values.find("Id"); id != f.values.end())
			config.name = id->second;
		return config;
	}

	void add(Fields &f, std::optional<Id> id)
	{
		require(id.has_value(), "invalid component parameters");
		if (f.values.contains("Id"))
		{
			auto const name{f.get("Id")};
			require(name != "-" && name.find(',') == Text::npos && names.emplace(name, *id).second,
			        "invalid or duplicate Id");
		}
		if (f.values.contains("I2t"))
			require(net.SetFuseI2t(*id, f.real("I2t")), "I2t needs a fuse and a positive melting integral");
		if (f.values.contains("Open") || f.values.contains("ExtraR") || f.values.contains("ShortR"))
			require(net.SetFaults(*id, {f.flag("Open"), false, f.real("ExtraR", "0"), f.real("ShortR", "0")}),
			        "invalid branch fault");
	}

	void addBattery(Fields &f)
	{
		auto const bus{f.bus("Bus", "Battery")};
		mainBattery = mainBattery || bus == Bus::battery;
		auto const id{net.AddBattery(bus, battery(f), f.real("Fuse", "0"))};
		add(f, id);
		if (f.flag("CellShort"))
			require(net.SetCellShorted(*id, true), "invalid cell fault");
	}

	void addLoad(Fields &f)
	{
		auto const id{load(net, f)};
		add(f, id);
		if (f.values.contains("Device"))
			require(supply.Wire(device(f.get("Device")), *id, f.integer("Channel", "0")),
			        "duplicate device or incompatible load/channel");
	}

	void charger(Fields &f)
	{
		using enum Circuit::Isolation;
		static std::map<Text, Circuit::Isolation> const modes{
		    {"BR", reverseCurrentRelay}, {"Diode", diode}, {"Electronic", electronic}};
		Circuit::ChargerConfig c;
		c.isolation = lookup(modes, f.get("Type"));
		c.feederOhms = f.real("FeederR");
		c.cableOhms = f.real("CableR");
		c.fuseAmps = f.real("Fuse");
		c.chargeAmps = f.real("Limit", "0");
		if (c.isolation == reverseCurrentRelay)
		{
			c.bac = coil(f);
			c.pickupVolts = f.real("PickupV");
			c.reverseAmps = f.real("ReverseA");
			c.tripDelay = f.real("Trip");
		}
		if (c.isolation == diode)
			c.diodeDrop = f.real("Drop");
		require(net.AddCharger(lookup(names, f.get("Source")), c), "invalid charger or incompatible source");
		if (f.values.contains("I2t"))
			require(net.SetFuseI2t(net.Charging()->cable, f.real("I2t")), "invalid charger fuse integral");
		if (f.flag("FailedBR"))
			require(c.isolation == reverseCurrentRelay && net.SetReverseRelayFailed(true), "BR required");
	}

	Circuit::Coils list(Text ids) const
	{
		Circuit::Coils result;
		if (ids == "-")
			return result;
		require(!ids.ends_with(','), "incomplete coil list");
		while (!ids.empty())
			result.emplace_back(lookup(names, take(ids, ",")));
		return result;
	}

	void phase(Fields &f)
	{
		auto const from{position(f.get("From"))};
		auto const to{position(f.get("To"))};
		auto &steps{program.transitions};
		if (steps.empty() || steps.back().from != from || steps.back().to != to)
			steps.emplace_back(from, to, std::vector<Circuit::Phase>{});
		steps.back().phases.emplace_back(list(f.get("On")), list(f.get("Closed", "-")),
		                                 list(f.get("Open", "-")), f.real("End"));
	}

	void jumpers(Fields &f)
	{
		auto const control{f.real("Control", "0")};
		auto const converter{f.real("Converter", "0")};
		require(!hasJumpers && control >= 0 && converter >= 0 && (control > 0 || converter > 0), "invalid or duplicate jumpers");
		hasJumpers = true;
		supply.config.controlJumperOhms = control;
		supply.config.converterJumperOhms = converter;
	}

	void switching(Fields &f)
	{
		using Valve = Circuit::PantographValve;
		static std::map<Text, Valve> const valves{{"Front", Valve::front}, {"Rear", Valve::rear}, {"Common", Valve::common}};
		if (f.kind == "Winding")
		{
			auto const key{f.get("Name")};
			auto const config{winding(f, key)};
			Contactor check;
			require(check.Initialize(config) && windings.emplace(key, config).second, "invalid or duplicate winding");
		}
		else if (f.kind == "Coil")
		{
			require(f.values.contains("Id"), "missing Id");
			auto const config{coil(f)};
			auto const id{net.AddContactor(f.bus(), config, f.real("Fuse", "0"))};
			add(f, id);
		}
		else if (f.kind == "Contact")
			add(f, net.AddContact(lookup(names, f.get("Coil")), f.bus("From", {}), f.bus("To", {}),
			                      f.real("R"), f.flag("NC"), f.real("Fuse", "0")));
		else if (f.kind == "Position")
			program.rows.emplace_back(position(f.get("At")), list(f.get("On")));
		else if (f.kind == "Phase")
			phase(f);
		else if (f.kind == "Valve")
			add(f, net.AddPantographValve(lookup(valves, f.get("End")), coil(f)));
		else if (f.kind == "Compressor")
			require(net.AddAuxiliaryCompressor({coil(f), f.real("R"), f.real("K"), f.real("J"), f.real("Friction"),
			                                    f.real("Displacement"), f.real("Efficiency"), f.real("Tank"), f.real("Fuse"),
			                                    f.real("CutIn"), f.real("CutOut")}), "invalid or duplicate compressor");
		else
			throw std::invalid_argument("unknown row type");
	}

	void read(Fields &f)
	{
		if (f.kind == "Battery")
			addBattery(f);
		else if (f.kind == "Load")
			addLoad(f);
		else if (f.kind == "Link")
			add(f, net.Connect(f.bus("From", {}), f.bus("To", {}), f.real("R"), f.real("Fuse", "0")));
		else if (f.kind == "Rotary" || f.kind == "Supply")
			add(f, generator(net, f));
		else if (f.kind == "Charger")
			charger(f);
		else if (f.kind == "Starter")
			add(f, net.AddStarter(f.bus(), f.real("R"), f.real("Fuse", "0")));
		else if (f.kind == "Jumpers")
			jumpers(f);
		else
			switching(f);
		if (!f.values.empty())
			throw std::invalid_argument(std::format("unknown key {}", f.values.begin()->first));
	}

	void finish()
	{
		require(supply.HasCircuit(), "empty circuit");
		require(!mainBattery || supply.config.nominalBatteryVoltage > 0, "battery needs Light: LMaxVoltage");
		if (!program.rows.empty() || !program.transitions.empty())
			require(net.SetProgram(std::move(program)), "invalid positions, coils or phase interlocks");
	}
};
} // namespace

bool LowVoltageSupply::LoadDefinition(std::span<std::string const> rows)
{
	if (rows.empty() && !fromDefinition)
		return true;
	Network next;
	next.supply.config = config;
	next.supply.config.controlJumperOhms = 0;
	next.supply.config.converterJumperOhms = 0;
	next.supply.batteryOn = batteryOn;
	next.supply.batteryVoltage = config.nominalBatteryVoltage;
	next.supply.fromDefinition = !rows.empty();
	if (!rows.empty())
	{
		std::size_t row{};
		try
		{
			require(rows.front() == "LowVoltage:" && rows.back() == "END-LV", "expected LowVoltage: and END-LV");
			for (row = 1; row + 1 < rows.size(); ++row)
			{
				Fields fields{rows[row]};
				next.read(fields);
			}
			next.finish();
		}
		catch (std::invalid_argument const &error)
		{
			WriteLog(std::format("LowVoltage row {} ({}): {}", row, rows[row].substr(0, 60), error.what()));
			return false;
		}
	}
	*this = std::move(next.supply);
	return true;
}

} // namespace physics
