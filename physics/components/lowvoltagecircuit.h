/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "physics/components/auxiliarybattery.h"
#include "physics/components/contactor.h"
#include "physics/components/lowvoltagebus.h"
#include "physics/components/lowvoltagemeters.h"
#include "physics/components/rotaryconverter.h"

#include <array>
#include <optional>
#include <span>
#include <variant>
#include <vector>

namespace physics
{

// Local DC network. Branch indices stay valid when more equipment is added.
class LowVoltageCircuit
{
  public:
	using Bus = LowVoltageBus;
	using BranchId = std::size_t;
	using Battery = std::variant<AuxiliaryBattery, AuxiliaryBatteryFor<StorageTechnology::nickelIron>,
	                             AuxiliaryBatteryFor<StorageTechnology::nickelCadmium>>;

	struct SwitchEvent
	{
		double time{}; // seconds from the start of this step
		BranchId branch{};
		bool enabled{};
	};

	struct Position
	{
		int main{};
		int shunt{};
		bool operator==(Position const &) const = default;
	};
	using Coils = std::vector<BranchId>;
	struct Row
	{
		Position position;
		Coils on;
	};
	struct Phase
	{
		Coils on; // complete command, including windings retained from the previous phase
		Coils waitClosed;
		Coils waitOpen;
		double endFraction{}; // absolute fraction of the controller switching interval
	};
	struct Transition
	{
		Position from;
		Position to;
		std::vector<Phase> phases;
	};
	struct Program
	{
		std::vector<Row> rows;
		std::vector<Transition> transitions;
	};

	struct Balance
	{
		RotaryConverter::Energy rotary;
		double lineInputJ{}; // static converters, excluding rotary.inputJ
		double dieselInputJ{}; // mechanical energy
		double axleInputJ{};
		double conversionLossJ{}; // includes local DC/DC conversion
		double seconds{};
		double exportedJ{}; // signed energy at the local cable terminals
		double sourceJ{}; // external sources at their terminals
		double batteryJ{}; // positive on discharge
		double loadJ{};
		double wireJ{};
		double chargerJ{}; // blocking diode and series charge regulator
		double poweredPressurePeak{}; // highest pantograph pressure with control power, bar
		double maxResidual{}; // largest accepted bus current imbalance in A
		std::size_t iterations{};
		std::size_t intervals{};
	};

	// Resistances in ohms (strictly positive). Zero fuse rating means no fuse.
	[[nodiscard]] std::optional<BranchId> AddSource(Bus bus, double emf, double resistance, double fuseAmps = 0);
	[[nodiscard]] std::optional<BranchId> AddLoad(Bus bus, double resistance, double fuseAmps = 0);
	[[nodiscard]] std::optional<BranchId> Connect(Bus from, Bus to, double resistance, double fuseAmps = 0);
	// One branch per winding, independent of how many auxiliary poles it drives.
	[[nodiscard]] std::optional<BranchId> AddContactor(Bus bus, Contactor::Config const &config, double fuseAmps = 0);
	[[nodiscard]] std::optional<BranchId> AddContact(BranchId coil, Bus from, Bus to, double wireOhms,
	                                                 bool normallyClosed = false, double fuseAmps = 0);
	[[nodiscard]] std::size_t CoilCount() const { return windings.size(); }
	[[nodiscard]] BranchId CoilBranch(std::size_t index) const { return windings.at(index).branch; }
	[[nodiscard]] Contactor const &ContactorAt(BranchId id) const;
	[[nodiscard]] bool Commanded(BranchId id) const { return branches.at(id).enabled; }

	// The position observer owns only the windings listed in the program.
	[[nodiscard]] bool SetProgram(Program definition);
	[[nodiscard]] bool HasProgram() const { return !program.rows.empty(); }
	[[nodiscard]] bool RequestPosition(Position position, double switchingSeconds = 0);
	[[nodiscard]] Position ObservedPosition() const { return observed; }
	[[nodiscard]] bool Synchronized() const;
	[[nodiscard]] Position AppliedPosition() const { return applied; }
	[[nodiscard]] bool InTransition() const { return switching; }
	[[nodiscard]] bool PositionKnown() const { return positionKnown; }

	// The output switch is independent of the motor supply, including during rundown.
	[[nodiscard]] std::optional<BranchId> AddRotaryConverter(RotaryConverter::Config const &config, double fuseAmps = 0);
	[[nodiscard]] bool SetRotarySupply(double volts);
	[[nodiscard]] RotaryConverter const *Rotary() const { return machines.empty() ? nullptr : &machines.front().model; }
	[[nodiscard]] bool RestoreRotary(RotaryConverter::State const &saved);

	[[nodiscard]] RotaryConverter const *RotaryAt(BranchId id) const;
	[[nodiscard]] bool SetRotarySupply(BranchId id, double volts);
	[[nodiscard]] bool SetExcitationFault(BranchId id, RotaryConverter::ExcitationFault fault);

	enum class DriveType { diesel, axle, staticConverter, dcDc };
	struct SupplyConfig
	{
		DriveType drive{};
		double volts{}; // regulated open-circuit output
		double ohms{};
		double amps{};
		double efficiency{};
		double cutIn{}; // engine/axle rpm or input volts
		double ratedInput{};
		Bus input{Bus::battery}; // local DC/DC only
	};
	struct Inputs
	{
		double dieselRpm{};
		double axleRpm{};
		double lineVolts{};
	};
	[[nodiscard]] std::optional<BranchId> AddSupply(Bus output, SupplyConfig const &config, double fuseAmps = 0);
	[[nodiscard]] bool SetInputs(Inputs values);
	[[nodiscard]] bool UsesLine() const;

	// Armature resistance excludes the resistance already modelled by the pack and its leads.
	[[nodiscard]] std::optional<BranchId> AddStarter(Bus bus, double ohms, double fuseAmps = 0);
	[[nodiscard]] bool HasStarter() const { return starter.has_value(); }
	void StopCranking();
	[[nodiscard]] double Crank(double flux, double saturationAmps, double radiansPerSecond);

	enum class Isolation { reverseCurrentRelay, diode, electronic };
	struct ChargerConfig
	{
		Isolation isolation{Isolation::reverseCurrentRelay};
		double feederOhms{}; // converter to control
		double cableOhms{}; // control to battery, including return
		double fuseAmps{60};
		double pickupVolts{103};
		double reverseAmps{12};
		double tripDelay{}; // seconds above reverse threshold
		Contactor::Config bac{};
		double diodeDrop{};
		double chargeAmps{}; // optional series regulator, required for electronic isolation
	};
	struct ChargingState
	{
		BranchId converter{};
		BranchId feeder{};
		BranchId cable{};
		std::optional<BranchId> bac{};
		double reverseSeconds{};
		bool tripped{};
		bool failed{};
	};
	[[nodiscard]] bool AddCharger(BranchId converter, ChargerConfig const &config);
	[[nodiscard]] bool SelectConverter(BranchId id);
	[[nodiscard]] bool SetReverseRelayFailed(bool failed);
	[[nodiscard]] ChargingState const *Charging() const { return charger ? &charger->state : nullptr; }
	[[nodiscard]] std::optional<BranchId> AddExternalCharger(double volts, double ohms, double amps);

	struct CompressorConfig
	{
		Contactor::Config contactor;
		double resistance{}; // armature and leads, ohm
		double motorConstant{}; // V/(rad/s) and Nm/A
		double inertia{}; // kg m^2
		double friction{}; // Nm
		double displacement{}; // free air, m^3/rad at the motor shaft
		double efficiency{}; // isothermal compression work / shaft work after friction
		double reservoir{}; // m^3
		double fuseAmps{};
		double cutIn{4.2}; // gauge bar
		double cutOut{4.8};
	};
	struct CompressorState
	{
		BranchId motor{};
		BranchId contactor{};
		double speed{}; // rad/s
		double pressure{}; // gauge bar
		double flow{}; // delivered free air, m^3/s
		bool cutOut{};
	};
	[[nodiscard]] bool AddAuxiliaryCompressor(CompressorConfig const &config);
	[[nodiscard]] CompressorState const *Compressor() const { return pump ? &pump->state : nullptr; }
	[[nodiscard]] double CompressorCutIn() const { return pump.value().config.cutIn; }
	[[nodiscard]] bool SetCompressorSupply(bool requested, double pressure, double maxPressure, bool isolated = true);

	enum class PantographValve { front, rear, common, count };
	[[nodiscard]] std::optional<BranchId> AddPantographValve(PantographValve valve, Contactor::Config const &config);
	[[nodiscard]] bool HasValveCoils() const { return valves[0] || valves[1] || valves[2]; }
	[[nodiscard]] bool ValveCommand(PantographValve valve, bool fallback) const;
	// An unwired valve follows the existing instantaneous command.
	[[nodiscard]] bool OperateValve(PantographValve valve, bool command, bool fitted = true);

	struct BulbConfig
	{
		double volts{};
		double watts{};
		double coldFraction{}; // Rcold / Rrated
		double thermalTime{}; // seconds
		double exponent{3.4};
	};
	struct MotorConfig
	{
		double volts{};
		double resistance{}; // armature and leads, ohm
		double constant{}; // Nm/A and V/(rad/s)
		double inertia{}; // kg m^2
		double torque{}; // constant shaft load, Nm
	};
	[[nodiscard]] std::optional<BranchId> AddBulb(Bus bus, BulbConfig const &config, double fuseAmps = 0);
	[[nodiscard]] std::optional<BranchId> AddMotor(Bus bus, MotorConfig const &config, double fuseAmps = 0);
	enum class LoadType { none, resistor, bulb, regulated, motor, current };
	[[nodiscard]] LoadType TypeOfLoad(BranchId id) const;
	// Relative brightness for bulbs and regulated lamps, relative speed for DC drives.
	[[nodiscard]] double Output(BranchId id) const;

	// The circuit owns the initialized pack. All its sections form one series string.
	[[nodiscard]] std::optional<BranchId> AddBattery(Battery battery, double fuseAmps = 0);
	[[nodiscard]] std::optional<BranchId> AddBattery(Bus bus, Battery battery, double fuseAmps = 0);
	[[nodiscard]] Battery const &BatteryAt(BranchId id) const;
	// Below the knee the load becomes resistive, with no current at zero voltage.
	[[nodiscard]] std::optional<BranchId> AddCurrentLoad(Bus bus, double amps, double kneeVoltage, double fuseAmps = 0);
	[[nodiscard]] std::optional<BranchId> AddPowerLoad(Bus bus, double watts, double kneeVoltage, double fuseAmps = 0);
	// A limited converter cannot absorb reverse current. Plain sources remain bidirectional.
	[[nodiscard]] bool LimitSource(BranchId id, double amps);
	[[nodiscard]] bool SetSource(BranchId id, double emf, double resistance);
	[[nodiscard]] bool SetEnabled(BranchId id, bool enabled);
	[[nodiscard]] bool ReplaceFuse(BranchId id);
	// A positive melting integral selects a thermal fuse. The branch supplies its rated amps.
	[[nodiscard]] bool SetFuseI2t(BranchId id, double ampSquaredSeconds);
	[[nodiscard]] double FuseHeat(BranchId id) const { return branches.at(id).heat; } // fraction of melting heat
	[[nodiscard]] bool BlowFuse(BranchId id);

	// Persistent damage is independent of switch commands. Zero ohms clears a link or load fault.
	struct Faults
	{
		bool open{}; // broken battery string, winding or converter
		bool welded{}; // armature stuck closed
		double extraOhms{}; // link
		double shortOhms{}; // load bypassed by a finite resistance
		[[nodiscard]] bool Active() const { return open || welded || extraOhms > 0 || shortOhms > 0; }
	};
	[[nodiscard]] bool SetFaults(BranchId id, Faults faults);
	[[nodiscard]] Faults const &FaultsAt(BranchId id) const { return branches.at(id).faults; }
	[[nodiscard]] bool SetCellShorted(BranchId pack, bool shorted);
	[[nodiscard]] bool CellShorted(BranchId pack) const;
	[[nodiscard]] bool SetExcitationFault(RotaryConverter::ExcitationFault fault);
	// A vehicle-wide converter outage is independent of a failed individual generator.
	void SetConverterOutage(bool failed);
	[[nodiscard]] std::size_t BranchCount() const { return branches.size(); }

	// Opening the disconnect breaks links to the battery bus. Local terminal loads stay connected.
	bool Update(bool batteryOn, double seconds = 0, std::span<SwitchEvent const> events = {}, unsigned iterationLimit = 64);
	struct Unit
	{
		LowVoltageCircuit *circuit{};
		bool batteryOn{};
	};
	struct Cable
	{
		std::size_t first{};
		std::size_t second{};
		Bus bus{Bus::control};
		double ohms{}; // both ends and return
		double current{}; // positive first to second
	};
	[[nodiscard]] static bool UpdateConsist(std::span<Unit const> units, std::span<Cable> cables, double seconds,
	                                       unsigned iterationLimit = 64);
	[[nodiscard]] LowVoltageMeters ReadMeters(bool batteryOn) const;
	[[nodiscard]] Balance const &LastBalance() const { return balance; }
	[[nodiscard]] bool Empty() const { return branches.empty(); }
	[[nodiscard]] LowVoltageReading const &Reading(Bus bus) const { return readings.at(static_cast<std::size_t>(bus)); }
	[[nodiscard]] double Current(BranchId id) const { return branches.at(id).current; }
	[[nodiscard]] bool FuseBlown(BranchId id) const { return branches.at(id).blown; }

  private:
	enum class Kind { source, load, link, currentLoad, powerLoad, coil, motor };
	enum class Region { linear, blocked, limited };
	struct Branch
	{
		Kind kind;
		Bus from;
		Bus to;
		double emf;
		double resistance;
		double fuseAmps;
		bool enabled{true};
		bool blown{};
		double current{};
		double currentLimit{};
		double demand{};
		double knee{};
		Region region{Region::linear};
		std::optional<std::size_t> pack{};
		std::optional<std::size_t> winding{}; // coil or mechanically linked pole
		bool normallyClosed{};
		bool programmed{};
		bool allowReverse{};
		bool managed{}; // controlled by the pneumatic equipment
		bool oneWay{}; // link with forward drop in emf
		Faults faults{};
		bool outage{};
		bool driven{}; // internally computed EMF
		bool unpowered{};
		double fuseTime{}; // cooling time constant, zero for instantaneous protection
		double heat{};
		[[nodiscard]] double LinkOhms() const { return resistance + faults.extraOhms; }
		[[nodiscard]] double UsefulCurrent() const { return faults.shortOhms > 0 ? 0.0 : current; }
		[[nodiscard]] bool Available() const { return enabled && !blown && !faults.open && !outage && !unpowered; }
		[[nodiscard]] double TimeToMelt() const;

		[[nodiscard]] double Conductance(double volts) const;
		[[nodiscard]] bool Conducts(bool batteryOn) const;
	};
	struct Winding
	{
		Contactor model;
		BranchId branch;
		double switchIn{}; // shared phase deadline relative to the current substep
	};
	std::vector<Winding> windings;
	double trialSeconds{};
	Program program;
	Position applied{};
	Position observed{};
	Position previous{};
	bool switching{};
	double switchingTime{};
	std::optional<Phase> interlock;
	std::size_t phaseIndex{};
	double switchingElapsed{};
	bool positionKnown{true};

	[[nodiscard]] bool isCoil(BranchId id) const;
	void command(Coils const &on, double switchIn = 0);
	[[nodiscard]] double prepareContacts(double seconds);
	[[nodiscard]] Contactor::Trial evaluate(Winding const &coil, double seconds) const;
	[[nodiscard]] double conductance(Branch const &branch, double volts) const;

	struct Machine
	{
		RotaryConverter model;
		BranchId branch;
		double supply{};
		RotaryConverter::Port port{};
	};
	std::vector<Machine> machines;
	struct Starter
	{
		BranchId branch;
		double backEmf{};
		double saturationAmps{};
		[[nodiscard]] double current(double volts, double ohms) const;
	};
	std::optional<Starter> starter;
	struct Supply
	{
		SupplyConfig config;
		BranchId branch;
		double inputSiemens{};
		double low{};
		double high{};
		[[nodiscard]] double emf(double input) const;
	};
	std::vector<Supply> supplies;
	Inputs inputs;
	void prepareSources();
	[[nodiscard]] bool isolateDrives();
	[[nodiscard]] bool setConversionVoltage();
	[[nodiscard]] bool updateConversion();
	void accountSupplies(double seconds);
	[[nodiscard]] bool advanceRotary(double duration);

	struct Charger
	{
		ChargingState state;
		double pickupVolts;
		double reverseAmps;
		double tripDelay;
	};
	std::optional<Charger> charger;
	[[nodiscard]] bool prepareRelay(double &duration);
	void advanceRelay(double duration);
	[[nodiscard]] bool reverseOverload() const;
	[[nodiscard]] bool selectLinkRegions(bool batteryOn);

	struct Pump
	{
		CompressorConfig config;
		CompressorState state;
		bool requested{};
		double maxPressure{};
		bool isolated{};
	};
	std::optional<Pump> pump;
	std::array<std::optional<BranchId>, static_cast<std::size_t>(PantographValve::count)> valves{};
	void prepareCompressor();
	[[nodiscard]] bool advanceCompressor(double duration);
	[[nodiscard]] double compressorStep() const;

	struct Filament
	{
		BranchId branch;
		BulbConfig config;
		double heat{}; // normalized temperature rise
	};
	struct Drive
	{
		BranchId branch;
		MotorConfig config;
		double speed{}; // rad/s
	};
	std::vector<Filament> bulbs;
	std::vector<Drive> drives;
	[[nodiscard]] bool advanceLoads(double seconds);
	[[nodiscard]] double loadStep(double limit) const;
	[[nodiscard]] bool selectMotorRegions(bool batteryOn);

	struct Pack
	{
		Battery model;
		BranchId branch;
		int series;
		StoragePort::Result trial;
	};
	std::vector<Pack> packs;
	std::vector<Branch> branches;
	Balance balance;
	std::array<LowVoltageReading, static_cast<std::size_t>(Bus::count)> readings{};

	[[nodiscard]] std::optional<BranchId> add(Branch branch);
	struct Grid
	{
		std::span<Unit const> units;
		std::span<Cable> cables;
		unsigned iterationLimit;
		void updateVoltages();
		[[nodiscard]] double updateCurrents();
		[[nodiscard]] bool settle();
		[[nodiscard]] bool solve();
		[[nodiscard]] bool advance(double seconds);
		[[nodiscard]] bool advanceInterval(double seconds);
	};
	void updateCurrents(bool batteryOn);
	[[nodiscard]] double residual() const;
	[[nodiscard]] bool selectRegions(bool batteryOn);
	[[nodiscard]] bool preparePacks();
	[[nodiscard]] bool checkPacks(double &duration, bool &opened);
	[[nodiscard]] bool commitPacks(double duration);
	[[nodiscard]] StoragePort::Input inputFor(Pack const &pack, double duration) const;
	[[nodiscard]] bool isolatedBank() const;
	[[nodiscard]] double stepLimit() const;
	[[nodiscard]] bool commitInterval(double duration);
	void accept(LowVoltageCircuit &trial);
	[[nodiscard]] bool run(bool batteryOn, double seconds, std::span<SwitchEvent const> events, unsigned iterationLimit);
	[[nodiscard]] bool checkFuses(double &duration);
	[[nodiscard]] bool advanceFuses(double duration);
	void account(double seconds);
};

} // namespace physics
