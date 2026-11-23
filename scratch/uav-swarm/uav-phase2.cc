#include "ns3/aodv-helper.h"
#include "ns3/applications-module.h"
#include "ns3/core-module.h"
#include "ns3/flow-monitor-helper.h"
#include "ns3/internet-module.h"
#include "ns3/mobility-module.h"
#include "ns3/netanim-module.h"
#include "ns3/network-module.h"
#include "ns3/propagation-module.h"
#include "ns3/wifi-module.h"
#include "ns3/ipv4-l3-protocol.h"
#include "ns3/seq-ts-header.h"
#include "ns3/udp-header.h"
#include <map>
#include "ns3/address.h"
#include "airsim-udp-bridge.h"

#include <cmath>
#include <filesystem>
#include <functional>
#include <system_error>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

using namespace ns3;

// ============================================================
// Configuration
// ============================================================

static uint32_t g_numUavs = 6;
static double g_simTime = 20.0;
static double g_speed = 2.0;
static double g_mobilityChangeTime = 10.0;
static bool g_useAirSim = false;
static std::string g_airSimBindAddress = "0.0.0.0";
static uint32_t g_airSimPort = 41451;
static double g_airSimUpdateMs = 50.0;
static double g_airSimStaleTimeout = 1.0;
static double g_airSimInitTimeout = 5.0;
static double g_airSimScaleX = 1.0;
static double g_airSimScaleY = 1.0;
static double g_airSimScaleZ = -1.0;
static double g_airSimOffsetX = 0.0;
static double g_airSimOffsetY = 0.0;
static double g_airSimOffsetZ = 0.0;

static const double g_neighborRange = 150.0;
static std::string g_outputDir = "results/phase2";

static std::string
OutputPath(const std::string& filename)
{
    return (std::filesystem::path(g_outputDir) / filename).string();
}

static bool
PrepareOutputDirectory()
{
    std::error_code error;
    std::filesystem::create_directories(g_outputDir, error);
    if (error)
    {
        std::cerr << "[ERROR] Cannot create output directory '" << g_outputDir
                  << "': " << error.message() << "\n";
        return false;
    }
    return true;
}

static bool
CleanPreviousRunOutputs()
{
    const std::vector<std::string> generatedFiles = {
        "neighbors.csv", "airsim-mobility.csv", "packet-delivery.csv",
        "packet-delivery.csv.tmp", "pdr-results.csv", "pdr-results.csv.tmp",
        "packet-loss.csv", "packet-loss.csv.tmp", "trust-scores.csv",
        "trust-scores.csv.tmp", "summary.csv", "uav-phase2.xml",
        "uav-phase2.xml.tmp"
    };
    std::error_code error;
    for (const auto& filename : generatedFiles)
    {
        std::filesystem::remove(OutputPath(filename), error);
        if (error)
        {
            std::cerr << "[ERROR] Cannot remove previous output '" << OutputPath(filename)
                      << "': " << error.message() << "\n";
            return false;
        }
    }
    for (const auto& entry : std::filesystem::directory_iterator(g_outputDir, error))
    {
        if (error)
        {
            break;
        }
        const std::string name = entry.path().filename().string();
        if (name.rfind("uav-swarm-", 0) == 0 &&
            (entry.path().extension() == ".pcap" || entry.path().extension() == ".pcapng"))
        {
            std::filesystem::remove(entry.path(), error);
            if (error)
            {
                std::cerr << "[ERROR] Cannot remove previous packet capture '"
                          << entry.path().string() << "': " << error.message() << "\n";
                return false;
            }
        }
    }
    if (error)
    {
        std::cerr << "[ERROR] Cannot inspect output directory: " << error.message() << "\n";
        return false;
    }
    return true;
}

static bool
WriteAtomically(const std::string& filename,
                const std::function<void(std::ostream&)>& writer)
{
    const std::string finalPath = OutputPath(filename);
    const std::string temporaryPath = finalPath + ".tmp";
    {
        std::ofstream output(temporaryPath, std::ios::out | std::ios::trunc);
        if (!output.is_open())
        {
            std::cerr << "[ERROR] Cannot open temporary output file: " << temporaryPath << "\n";
            return false;
        }
        writer(output);
        output.flush();
        if (!output.good())
        {
            std::cerr << "[ERROR] Failed while writing: " << temporaryPath << "\n";
            return false;
        }
    }
    std::error_code error;
    std::filesystem::rename(temporaryPath, finalPath, error);
    if (error)
    {
        std::cerr << "[ERROR] Cannot replace output file '" << finalPath
                  << "': " << error.message() << "\n";
        return false;
    }
    return true;
}

struct AppPacketRecord
{
    uint32_t sequence{0};
    double txTimeS{0.0};
    double rxTimeS{-1.0};
    bool received{false};
    std::vector<uint32_t> forwarders;
};

static std::map<uint32_t, AppPacketRecord> g_packetRecords;
static uint32_t g_nextAppSequence = 0;
static Ipv4Address g_flowSourceAddress;
static Ipv4Address g_flowDestinationAddress;
static std::vector<uint64_t> g_forwardedByUav;
static std::vector<uint64_t> g_droppedByUav;

struct AirSimMobilityContext
{
    NodeContainer nodes;
    std::unique_ptr<AirSimUdpBridge> bridge;
    std::ofstream log;
    std::vector<Vector> lastPosition;
    std::vector<bool> hasPosition;
    std::vector<bool> stale;
    bool initialStatesReceived{false};
    bool initializationTimedOut{false};
};

Vector
TransformAirSimPosition(const AirSimUavState& state)
{
    return Vector(g_airSimScaleX * state.x + g_airSimOffsetX,
                  g_airSimScaleY * state.y + g_airSimOffsetY,
                  g_airSimScaleZ * state.z + g_airSimOffsetZ);
}

Vector
TransformAirSimVelocity(const AirSimUavState& state)
{
    return Vector(g_airSimScaleX * state.vx,
                  g_airSimScaleY * state.vy,
                  g_airSimScaleZ * state.vz);
}

void
PollAirSimMobility(AirSimMobilityContext* context)
{
    double now = Simulator::Now().GetSeconds();
    context->bridge->Poll(now);

    static bool firstPoll = true;

    if (firstPoll)
    {
        std::cout << "[AirSim] First UDP poll at t = "
                << now << " seconds" << std::endl;

        firstPoll = false;
    }

    if (context->bridge->HasInitialStates() && !context->initialStatesReceived)
    {
        context->initialStatesReceived = true;
        std::cout << "[AirSim] Initial state received for all UAVs at t = " << now << " s\n";
    }

    for (uint32_t i = 0; i < context->nodes.GetN(); ++i)
    {
        Ptr<MobilityModel> model = context->nodes.Get(i)->GetObject<MobilityModel>();
        const AirSimUavState* state = context->bridge->GetLatestState(i);
        bool fresh = context->bridge->HasFreshState(i, now, g_airSimStaleTimeout);
        if (fresh)
        {
            Vector position = TransformAirSimPosition(*state);
            Vector velocity = TransformAirSimVelocity(*state);

            model->SetPosition(position);

            Ptr<ConstantVelocityMobilityModel> velocityModel =
                DynamicCast<ConstantVelocityMobilityModel>(model);

            if (velocityModel != nullptr)
            {
                velocityModel->SetVelocity(velocity);
            }

            context->lastPosition[i] = position;
            context->hasPosition[i] = true;
            context->stale[i] = false;

            context->log << std::fixed << std::setprecision(6)
                        << now << ',' << i << ",Drone" << i + 1
                        << ',' << position.x
                        << ',' << position.y
                        << ',' << position.z
                        << ',' << velocity.x
                        << ',' << velocity.y
                        << ',' << velocity.z
                        << ',' << state->timestamp
                        << ",0\n";
            context->log.flush();
        }
        else if (state != nullptr)
        {
            if (!context->stale[i])
            {
                std::cerr << "[AirSim][WARN] UAV " << i << " state is stale at t = " << now
                          << " s; freezing its last known position.\n";
                context->stale[i] = true;
            }
            if (context->hasPosition[i])
            {
                model->SetPosition(context->lastPosition[i]);
            }
            Vector position = context->hasPosition[i] ? context->lastPosition[i] : model->GetPosition();
            context->log << std::fixed << std::setprecision(6) << now << ',' << i << ",Drone" << i + 1
                         << ',' << position.x << ',' << position.y << ',' << position.z
                         << ",0.000000,0.000000,0.000000," << state->timestamp << ",1\n";
            context->log.flush();
        }
    }
    Simulator::Schedule(MilliSeconds(g_airSimUpdateMs), &PollAirSimMobility, context);
}

void
CheckAirSimInitialization(AirSimMobilityContext* context)
{
    if (!context->initialStatesReceived)
    {
        context->initializationTimedOut = true;
        std::cerr << "[AirSim][ERROR] Telemetry initialization timeout after " << g_airSimInitTimeout
                  << " seconds. Missing:";
        for (uint32_t id : context->bridge->GetMissingInitialUavIds())
        {
            std::cerr << " Drone" << id + 1;
        }
        std::cerr << ". Stopping simulation.\n";
        Simulator::Stop();
    }
}

void
LogNeighbors(NodeContainer nodes, std::ofstream* neighborFile)
{
    double now = Simulator::Now().GetSeconds();
    for (uint32_t i = 0; i < nodes.GetN(); ++i)
    {
        Ptr<MobilityModel> source = nodes.Get(i)->GetObject<MobilityModel>();
        Vector position = source->GetPosition();
        Ptr<ConstantVelocityMobilityModel> velocityModel =
            DynamicCast<ConstantVelocityMobilityModel>(source);
        Vector velocity = velocityModel ? velocityModel->GetVelocity() : Vector(0.0, 0.0, 0.0);
        for (uint32_t j = 0; j < nodes.GetN(); ++j)
        {
            if (i == j)
            {
                continue;
            }
            Vector other = nodes.Get(j)->GetObject<MobilityModel>()->GetPosition();
            double distance = CalculateDistance(position, other);
            if (distance <= g_neighborRange)
            {
                *neighborFile << std::fixed << std::setprecision(3) << now << ',' << i << ',' << j << ','
                              << distance << ',' << position.x << ',' << position.y << ',' << position.z << ','
                              << velocity.x << ',' << velocity.y << ',' << velocity.z << '\n';
                neighborFile->flush();
            }
        }
    }
    if (now + 1.0 < g_simTime)
    {
        Simulator::Schedule(Seconds(1.0), &LogNeighbors, nodes, neighborFile);
    }
}

// ============================================================
// Change UAV mobility
// ============================================================

void
ChangeMobility(NodeContainer nodes)
{
    std::cout
        << "\n[INFO] Changing UAV mobility at t = "
        << Simulator::Now().GetSeconds()
        << " s\n";

    for (uint32_t i = 0; i < nodes.GetN(); ++i)
    {
        Ptr<ConstantVelocityMobilityModel> model =
            nodes.Get(i)->GetObject<
                ConstantVelocityMobilityModel>();

        if (model == nullptr)
        {
            std::cerr
                << "[ERROR] UAV "
                << i
                << " does not have ConstantVelocityMobilityModel\n";

            continue;
        }

        if (i % 2 == 0)
        {
            // UAV0, UAV2, UAV4
            model->SetVelocity(
                Vector(
                    -g_speed,
                    1.0,
                    0.0));
        }
        else
        {
            // UAV1, UAV3, UAV5
            model->SetVelocity(
                Vector(
                    -g_speed,
                    -1.0,
                    0.0));
        }
    }
}


// ============================================================
// packet delivery
// ============================================================

static bool
IsTrackedDataFlow(const Ipv4Header& header)
{
    return header.GetProtocol() == 17 && // UDP
           header.GetSource() == g_flowSourceAddress &&
           header.GetDestination() == g_flowDestinationAddress;
}

static bool
ExtractUdpSequence(Ptr<const Packet> packet, uint32_t& sequence)
{
    if (packet == nullptr)
    {
        return false;
    }

    Ptr<Packet> copy = packet->Copy();

    UdpHeader udpHeader;
    if (copy->RemoveHeader(udpHeader) == 0)
    {
        return false;
    }

    SeqTsHeader seqHeader;
    if (copy->RemoveHeader(seqHeader) == 0)
    {
        return false;
    }

    sequence = seqHeader.GetSeq();
    return true;
}

// UdpClient's Tx trace fires for each generated application packet.
// The callback order follows UdpClient's SeqTsHeader sequence order.
static void
OnTrackedApplicationTx(Ptr<const Packet> packet)
{
    (void)packet;

    const uint32_t sequence = g_nextAppSequence++;
    AppPacketRecord& record = g_packetRecords[sequence];
    record.sequence = sequence;
    record.txTimeS = Simulator::Now().GetSeconds();
}

// IPv4 UnicastForward fires at an intermediate UAV when it forwards this flow.
static void
OnTrackedFlowForward(uint32_t nodeId,
                     const Ipv4Header& header,
                     Ptr<const Packet> packet,
                     uint32_t interface)
{
    (void)interface;

    if (!IsTrackedDataFlow(header) || nodeId == 0 ||
        nodeId + 1 == g_numUavs)
    {
        return;
    }

    ++g_forwardedByUav.at(nodeId);

    uint32_t sequence = 0;
    if (ExtractUdpSequence(packet, sequence))
    {
        auto it = g_packetRecords.find(sequence);
        if (it != g_packetRecords.end())
        {
            if (it->second.forwarders.empty() ||
                it->second.forwarders.back() != nodeId)
            {
                it->second.forwarders.push_back(nodeId);
            }
        }
    }
}

// IPv4 Drop records network-layer drops for the tracked UDP flow.
static void
OnTrackedFlowDrop(uint32_t nodeId,
                  const Ipv4Header& header,
                  Ptr<const Packet> packet,
                  Ipv4L3Protocol::DropReason reason,
                  Ptr<Ipv4> ipv4,
                  uint32_t interface)
{
    (void)packet;
    (void)reason;
    (void)ipv4;
    (void)interface;

    if (IsTrackedDataFlow(header) && nodeId != 0 &&
        nodeId + 1 != g_numUavs)
    {
        ++g_droppedByUav.at(nodeId);
    }
}

// UdpServer's Rx trace is fired before UdpServer removes its SeqTsHeader.
// UdpServer Rx callback: receives Packet and sender Address.
static void
OnTrackedApplicationRx(Ptr<const Packet> packet, const Address& from)
{
    (void)from;

    if (packet == nullptr)
    {
        return;
    }

    Ptr<Packet> copy = packet->Copy();

    SeqTsHeader seqHeader;

    if (copy->RemoveHeader(seqHeader) == 0)
    {
        return;
    }

    auto it = g_packetRecords.find(seqHeader.GetSeq());

    if (it != g_packetRecords.end() &&
        !it->second.received)
    {
        it->second.received = true;
        it->second.rxTimeS =
            Simulator::Now().GetSeconds();
    }
}

// Refresh application-level CSV snapshots while the simulation is running.
// Each snapshot is written to a temporary file and atomically renamed, so readers
// never observe a half-written CSV. Unreceived packets remain PENDING until finalization.
static void
RefreshLiveMetricFiles()
{
    uint64_t txPackets = g_packetRecords.size();
    uint64_t rxPackets = 0;
    for (const auto& entry : g_packetRecords)
    {
        if (entry.second.received)
        {
            ++rxPackets;
        }
    }
    const uint64_t notYetReceived = txPackets - rxPackets;
    const double pdrPercent = txPackets > 0
        ? 100.0 * static_cast<double>(rxPackets) / static_cast<double>(txPackets)
        : 0.0;
    const double notReceivedPercent = txPackets > 0
        ? 100.0 * static_cast<double>(notYetReceived) / static_cast<double>(txPackets)
        : 0.0;

    WriteAtomically("packet-delivery.csv", [&](std::ostream& out) {
        out << "packet_id,source_uav,destination_uav,tx_time_s,rx_time_s,"
               "end_to_end_delay_ms,hop_count,forwarding_path,status\n";
        for (const auto& entry : g_packetRecords)
        {
            const AppPacketRecord& record = entry.second;
            std::string path = "UAV0";
            for (uint32_t forwarder : record.forwarders)
            {
                path += ">UAV" + std::to_string(forwarder);
            }
            path += ">UAV" + std::to_string(g_numUavs - 1);
            const uint32_t hops = static_cast<uint32_t>(record.forwarders.size()) + 1;
            out << record.sequence << ",0," << (g_numUavs - 1) << ","
                << std::fixed << std::setprecision(6) << record.txTimeS << ",";
            if (record.received)
            {
                out << record.rxTimeS << ","
                    << (record.rxTimeS - record.txTimeS) * 1000.0 << ",";
            }
            else
            {
                out << ",,";
            }
            out << hops << "," << path << ","
                << (record.received ? "DELIVERED" : "PENDING") << "\n";
        }
    });

    WriteAtomically("pdr-results.csv", [&](std::ostream& out) {
        out << "simulation_time_s,tx_packets,rx_packets,pdr_percent\n"
            << std::fixed << std::setprecision(4)
            << Simulator::Now().GetSeconds() << "," << txPackets << ","
            << rxPackets << "," << pdrPercent << "\n";
    });

    WriteAtomically("packet-loss.csv", [&](std::ostream& out) {
        out << "simulation_time_s,tx_packets,rx_packets,unreceived_packets,"
               "unreceived_percent\n"
            << std::fixed << std::setprecision(4)
            << Simulator::Now().GetSeconds() << "," << txPackets << ","
            << rxPackets << "," << notYetReceived << "," << notReceivedPercent << "\n";
    });

    WriteAtomically("trust-scores.csv", [&](std::ostream& out) {
        out << "simulation_time_s,uav_id,role,forward_events,ip_drop_events,observed_events,"
               "forwarding_trust_score_percent,status\n";
        for (uint32_t i = 0; i < g_numUavs; ++i)
        {
            const bool endpoint = (i == 0 || i == g_numUavs - 1);
            const uint64_t forwarded = g_forwardedByUav[i];
            const uint64_t dropped = g_droppedByUav[i];
            const uint64_t observed = forwarded + dropped;
            out << std::fixed << std::setprecision(4) << Simulator::Now().GetSeconds()
                << "," << i << "," << (endpoint ? "ENDPOINT" : "INTERMEDIATE")
                << "," << forwarded << "," << dropped << "," << observed << ",";
            if (endpoint)
            {
                out << "NA,ENDPOINT_NOT_SCORED\n";
            }
            else if (observed == 0)
            {
                out << "NA,NO_TRANSIT_OBSERVATIONS\n";
            }
            else
            {
                out << (100.0 * static_cast<double>(forwarded) /
                        static_cast<double>(observed)) << ",OBSERVED\n";
            }
        }
    });

    const double now = Simulator::Now().GetSeconds();
    if (now + 1.0 <= g_simTime)
    {
        Simulator::Schedule(Seconds(1.0), &RefreshLiveMetricFiles);
    }
}

// ============================================================
// Main
// ============================================================

int
main(int argc, char* argv[])
{
    // --------------------------------------------------------
    // Command-line arguments
    // --------------------------------------------------------

    CommandLine cmd(__FILE__);

    cmd.AddValue(
        "nUavs",
        "Number of UAV nodes",
        g_numUavs);

    cmd.AddValue(
        "simTime",
        "Simulation time in seconds",
        g_simTime);

    cmd.AddValue(
        "speed",
        "Initial UAV speed in m/s",
        g_speed);

    cmd.AddValue(
        "changeTime",
        "Time at which UAV velocities change",
        g_mobilityChangeTime);

    cmd.AddValue("outputDir", "Directory for all generated simulation files", g_outputDir);
    cmd.AddValue("useAirSim", "Receive Drone1..Drone6 mobility over UDP", g_useAirSim);
    cmd.AddValue("airSimBindAddress", "IPv4 address on which to bind the UDP receiver", g_airSimBindAddress);
    cmd.AddValue("airSimPort", "UDP port used by AirSim telemetry", g_airSimPort);
    cmd.AddValue("airSimUpdateMs", "Non-blocking AirSim receiver polling interval in milliseconds", g_airSimUpdateMs);
    cmd.AddValue("airSimStaleTimeout", "Seconds before an AirSim UAV state is stale", g_airSimStaleTimeout);
    cmd.AddValue("airSimInitTimeout", "Seconds to wait for all initial AirSim UAV states", g_airSimInitTimeout);
    cmd.AddValue("airSimScaleX", "AirSim-to-NS-3 X scale", g_airSimScaleX);
    cmd.AddValue("airSimScaleY", "AirSim-to-NS-3 Y scale", g_airSimScaleY);
    cmd.AddValue("airSimScaleZ", "AirSim-to-NS-3 Z scale", g_airSimScaleZ);
    cmd.AddValue("airSimOffsetX", "AirSim-to-NS-3 X offset in metres", g_airSimOffsetX);
    cmd.AddValue("airSimOffsetY", "AirSim-to-NS-3 Y offset in metres", g_airSimOffsetY);
    cmd.AddValue("airSimOffsetZ", "AirSim-to-NS-3 Z offset in metres", g_airSimOffsetZ);

    cmd.Parse(argc, argv);

    if (g_outputDir.empty() || !PrepareOutputDirectory() || !CleanPreviousRunOutputs())
    {
        return 1;
    }

    // --------------------------------------------------------
    // Safety adjustment
    // --------------------------------------------------------

    if (g_numUavs < 2)
    {
        std::cerr
            << "[ERROR] Number of UAVs must be at least 2.\n";

        return 1;
    }

    if (g_mobilityChangeTime >= g_simTime)
    {
        g_mobilityChangeTime =
            g_simTime / 2.0;
    }

    if (g_useAirSim && (g_airSimUpdateMs <= 0.0 || g_airSimStaleTimeout <= 0.0 ||
                        g_airSimInitTimeout <= 0.0 || g_airSimPort > 65535))
    {
        std::cerr << "[ERROR] AirSim update interval, timeouts, and port must be positive and valid.\n";
        return 1;
    }

    if (g_useAirSim && g_numUavs != 6)
    {
        std::cerr << "[ERROR] AirSim mode currently requires exactly 6 UAVs (Drone1..Drone6).\n";
        return 1;
    }

    if (g_useAirSim)
    {
        // External I/O is polled by scheduled events; real-time pacing lets it receive live telemetry.
        GlobalValue::Bind("SimulatorImplementationType", StringValue("ns3::RealtimeSimulatorImpl"));
    }

    // --------------------------------------------------------
    // Print configuration
    // --------------------------------------------------------

    std::cout << "\n";
    std::cout
        << "====================================================\n";
    std::cout
        << "        UAV SWARM - PHASE 2\n";
    std::cout
        << "     MOBILE AODV MULTI-HOP NETWORK\n";
    std::cout
        << "====================================================\n";

    std::cout
        << "Number of UAVs       : "
        << g_numUavs
        << "\n";

    std::cout
        << "Simulation time      : "
        << g_simTime
        << " seconds\n";

    std::cout
        << "Initial speed        : "
        << g_speed
        << " m/s\n";

    std::cout
        << "Mobility change time : "
        << g_mobilityChangeTime
        << " seconds\n";

    if (g_useAirSim)
    {
        std::cout << "AirSim mobility      : enabled\n"
                  << "AirSim UDP bind      : " << g_airSimBindAddress << ':' << g_airSimPort << "\n"
                  << "AirSim polling       : " << g_airSimUpdateMs << " ms\n"
                  << "AirSim mapping       : Drone1..Drone6 -> UAV0..UAV5\n";
    }

    // --------------------------------------------------------
    // Create UAV nodes
    // --------------------------------------------------------

    NodeContainer uavs;

    uavs.Create(g_numUavs);

    // --------------------------------------------------------
    // UAV mobility
    //
    // Baseline uses velocity-driven motion. AirSim mode uses position-only mobility
    // so no NS-3 trajectory is generated between telemetry updates.
    // --------------------------------------------------------

    MobilityHelper mobility;

    Ptr<ListPositionAllocator> positionAllocator = CreateObject<ListPositionAllocator>();

    // Initial positions:
    //
    // UAV0 -> (0,   0, 50)
    // UAV1 -> (100, 0, 50)
    // UAV2 -> (200, 0, 50)
    // UAV3 -> (300, 0, 50)
    // UAV4 -> (400, 0, 50)
    // UAV5 -> (500, 0, 50)

    for (uint32_t i = 0; i < g_numUavs; ++i)
    {
        // AirSim mode starts at a neutral placeholder; its first telemetry state is authoritative.
        positionAllocator->Add(g_useAirSim ? Vector(0.0, 0.0, 0.0) : Vector(i * 100.0, 0.0, 50.0));
    }

    mobility.SetPositionAllocator(
        positionAllocator);
    mobility.SetMobilityModel("ns3::ConstantVelocityMobilityModel");

    mobility.Install(uavs);

    // --------------------------------------------------------
    // Set initial UAV velocities
    // --------------------------------------------------------

    if (!g_useAirSim)
    {
        for (uint32_t i = 0; i < g_numUavs; ++i)
        {
            Ptr<ConstantVelocityMobilityModel> model =
                uavs.Get(i)->GetObject<ConstantVelocityMobilityModel>();
            if (model == nullptr)
            {
                std::cerr << "[ERROR] Could not obtain mobility model for UAV " << i << "\n";
                return 1;
            }

            if (i % 2 == 0)
            {
                model->SetVelocity(Vector(g_speed, 0.5, 0.0));
            }
            else
            {
                model->SetVelocity(Vector(g_speed, -0.5, 0.0));
            }
        }
    }

    // --------------------------------------------------------
    // Print initial UAV state
    // --------------------------------------------------------

    std::cout << "\nInitial UAV state:\n";

    for (uint32_t i = 0; i < g_numUavs; ++i)
    {
        Ptr<MobilityModel> model = uavs.Get(i)->GetObject<MobilityModel>();
        Vector position = model->GetPosition();
        Ptr<ConstantVelocityMobilityModel> velocityModel =
            DynamicCast<ConstantVelocityMobilityModel>(model);
        Vector velocity = velocityModel ? velocityModel->GetVelocity() : Vector(0.0, 0.0, 0.0);

        std::cout
            << "UAV "
            << i
            << " -> Position: ("
            << position.x
            << ", "
            << position.y
            << ", "
            << position.z
            << ")"
            << "  Velocity: ("
            << velocity.x
            << ", "
            << velocity.y
            << ", "
            << velocity.z
            << ")\n";
    }

    // --------------------------------------------------------
    // Wi-Fi channel
    //
    // One propagation-loss model only.
    // 2.412 GHz = 802.11g channel 1.
    // --------------------------------------------------------

// ============================================================
// Wi-Fi channel with a 150-metre communication range
// ============================================================

YansWifiChannelHelper channel;

channel.SetPropagationDelay(
    "ns3::ConstantSpeedPropagationDelayModel");

// Calculate free-space path loss.
channel.AddPropagationLoss(
    "ns3::FriisPropagationLossModel",
    "Frequency",
    DoubleValue(2.412e9));

// Enforce maximum communication distance.
channel.AddPropagationLoss(
    "ns3::RangePropagationLossModel",
    "MaxRange",
    DoubleValue(g_neighborRange));

    // Configure Wi-Fi PHY and connect it to the channel.
    YansWifiPhyHelper phy;
    phy.SetChannel(channel.Create());

    // --------------------------------------------------------
    // Wi-Fi
    // --------------------------------------------------------


    WifiHelper wifi;

    wifi.SetStandard(
        WIFI_STANDARD_80211g);

    wifi.SetRemoteStationManager(
        "ns3::ConstantRateWifiManager",
        "DataMode",
        StringValue("ErpOfdmRate6Mbps"),
        "ControlMode",
        StringValue("ErpOfdmRate6Mbps"),
        "RtsCtsThreshold",
        UintegerValue(0));

    WifiMacHelper mac;

    // No access point.
    // Every UAV communicates using ad-hoc Wi-Fi.
    mac.SetType(
        "ns3::AdhocWifiMac");

    NetDeviceContainer devices =
        wifi.Install(
            phy,
            mac,
            uavs);

    phy.EnablePcapAll(OutputPath("uav-swarm"));

    // --------------------------------------------------------
    // Internet stack + AODV
    // --------------------------------------------------------

    AodvHelper aodv;

    InternetStackHelper internet;

    internet.SetRoutingHelper(
        aodv);

    internet.Install(uavs);

    // --------------------------------------------------------
    // IPv4 addresses
    // --------------------------------------------------------

    Ipv4AddressHelper ipv4;

    ipv4.SetBase(
        "10.0.0.0",
        "255.255.255.0");

    Ipv4InterfaceContainer interfaces =
        ipv4.Assign(devices);

    g_flowSourceAddress = interfaces.GetAddress(0);
g_flowDestinationAddress = interfaces.GetAddress(g_numUavs - 1);
g_forwardedByUav.assign(g_numUavs, 0);
g_droppedByUav.assign(g_numUavs, 0);

for (uint32_t i = 0; i < g_numUavs; ++i)
{
    Ptr<Ipv4L3Protocol> ipv4L3 = uavs.Get(i)->GetObject<Ipv4L3Protocol>();
    if (ipv4L3 == nullptr)
    {
        std::cerr << "[ERROR] Could not access IPv4 L3 protocol for UAV "
                  << i << "\n";
        return 1;
    }

    if (!ipv4L3->TraceConnectWithoutContext(
            "UnicastForward",
            MakeBoundCallback(&OnTrackedFlowForward, i)))
    {
        std::cerr << "[ERROR] Could not connect UnicastForward trace for UAV "
                  << i << "\n";
        return 1;
    }

    if (!ipv4L3->TraceConnectWithoutContext(
            "Drop",
            MakeBoundCallback(&OnTrackedFlowDrop, i)))
    {
        std::cerr << "[ERROR] Could not connect IPv4 Drop trace for UAV "
                  << i << "\n";
        return 1;
    }
}

    // Neighbor output is retained for analysis/plot.py.  Rows are directed and include
    // all UAV pairs within the documented 150 m analysis neighborhood range.
    std::ofstream neighborFile(OutputPath("neighbors.csv"), std::ios::out | std::ios::trunc);
    if (!neighborFile.is_open())
    {
        std::cerr << "[ERROR] Could not open " << OutputPath("neighbors.csv") << "\n";
        return 1;
    }
    neighborFile << "time,uav_id,neighbor_id,distance_m,x_m,y_m,z_m,vx_mps,vy_mps,vz_mps\n";

    std::unique_ptr<AirSimMobilityContext> airSimContext;
    if (g_useAirSim)
    {
        airSimContext = std::make_unique<AirSimMobilityContext>();
        airSimContext->nodes = uavs;
        airSimContext->bridge =
            std::make_unique<AirSimUdpBridge>(g_numUavs, g_airSimBindAddress, g_airSimPort);
        airSimContext->lastPosition.assign(g_numUavs, Vector(0.0, 0.0, 0.0));
        airSimContext->hasPosition.assign(g_numUavs, false);
        airSimContext->stale.assign(g_numUavs, false);
        airSimContext->log.open(OutputPath("airsim-mobility.csv"), std::ios::out | std::ios::trunc);
        if (!airSimContext->log.is_open())
        {
            std::cerr << "[ERROR] Could not open " << OutputPath("airsim-mobility.csv") << "\n";
            return 1;
        }
        airSimContext->log << "time,uav_id,vehicle_name,x,y,z,vx,vy,vz,airsim_timestamp,stale\n";
        std::string bridgeError;
        if (!airSimContext->bridge->Start(bridgeError))
        {
            std::cerr << "[AirSim][ERROR] Could not start UDP bridge: " << bridgeError << '\n';
            return 1;
        }
        std::cout << "[AirSim] Waiting for telemetry on " << g_airSimBindAddress << ':'
                  << g_airSimPort << " (update=" << g_airSimUpdateMs << " ms, stale="
                  << g_airSimStaleTimeout << " s, init=" << g_airSimInitTimeout << " s)\n";
        for (uint32_t i = 0; i < g_numUavs; ++i)
        {
            std::cout << "[AirSim] Drone" << i + 1 << " -> Node" << i << "\n";
        }
    }


    
    // --------------------------------------------------------
    // NetAnim - UAV Swarm Visualization
    // --------------------------------------------------------

    AnimationInterface animation(
        OutputPath("uav-phase2.xml"));

    // Smooth UAV mobility updates.
    animation.SetMobilityPollInterval(
        MilliSeconds(50));

    // Record packet metadata.
    animation.EnablePacketMetadata(true);

    // --------------------------------------------------------
// Wi-Fi performance monitoring
// --------------------------------------------------------

// PHY-level transmission and reception drops.
animation.EnableWifiPhyCounters(
    Seconds(0),
    Seconds(g_simTime),
    Seconds(1.0));

// MAC-level transmission, reception and drops.
animation.EnableWifiMacCounters(
    Seconds(0),
    Seconds(g_simTime),
    Seconds(1.0));

    // Configure UAV labels, sizes and colors.
    for (uint32_t i = 0; i < g_numUavs; ++i)
    {
        std::string description =
            g_useAirSim
                ? "Drone" + std::to_string(i + 1) +
                      " / UAV-" + std::to_string(i)
                : "UAV-" + std::to_string(i);

        animation.UpdateNodeDescription(
            uavs.Get(i), description);

        animation.UpdateNodeSize(
            uavs.Get(i), 5.0, 5.0);

        switch (i % 6)
        {
            case 0:
                animation.UpdateNodeColor(uavs.Get(i), 0, 150, 255);
                break;
            case 1:
                animation.UpdateNodeColor(uavs.Get(i), 0, 200, 100);
                break;
            case 2:
                animation.UpdateNodeColor(uavs.Get(i), 255, 180, 0);
                break;
            case 3:
                animation.UpdateNodeColor(uavs.Get(i), 180, 100, 255);
                break;
            case 4:
                animation.UpdateNodeColor(uavs.Get(i), 255, 100, 100);
                break;
            case 5:
                animation.UpdateNodeColor(uavs.Get(i), 0, 210, 210);
                break;
        }
    }


    // --------------------------------------------------------
    // Print IP addresses
    // --------------------------------------------------------

    std::cout
        << "\nUAV IP addresses:\n";

    for (uint32_t i = 0; i < g_numUavs; ++i)
    {
        std::cout
            << "UAV "
            << i
            << " -> "
            << interfaces.GetAddress(i)
            << "\n";
    }

    // --------------------------------------------------------
    // UDP server
    //
    // Last UAV receives traffic.
    // --------------------------------------------------------

    uint16_t port = 9000;

    UdpServerHelper server(port);

    ApplicationContainer serverApps =
        server.Install(
            uavs.Get(g_numUavs - 1));
    if (!serverApps.Get(0)->TraceConnectWithoutContext(
        "Rx", MakeCallback(&OnTrackedApplicationRx)))
{
    std::cerr << "[ERROR] Could not connect UdpServer Rx trace\n";
    return 1;
}

    serverApps.Start(
        Seconds(1.0));

    serverApps.Stop(
        Seconds(g_simTime));

    // --------------------------------------------------------
    // UDP client
    //
    // UAV0 -> Last UAV
    // --------------------------------------------------------

    UdpClientHelper client(
        interfaces.GetAddress(
            g_numUavs - 1),
        port);

    client.SetAttribute(
        "MaxPackets",
        UintegerValue(100000));

    client.SetAttribute(
        "Interval",
        TimeValue(
            MilliSeconds(200)));

    client.SetAttribute(
        "PacketSize",
        UintegerValue(512));

    ApplicationContainer clientApps =
        client.Install(
            uavs.Get(0));
    if (!clientApps.Get(0)->TraceConnectWithoutContext(
        "Tx", MakeCallback(&OnTrackedApplicationTx)))
{
    std::cerr << "[ERROR] Could not connect UdpClient Tx trace\n";
    return 1;
}

    // Give AODV time to initialize.
    clientApps.Start(
        Seconds(5.0));

    clientApps.Stop(
        Seconds(g_simTime - 1.0));

    // --------------------------------------------------------
    // FlowMonitor
    // --------------------------------------------------------

    FlowMonitorHelper flowmonHelper;

    Ptr<FlowMonitor> monitor =
        flowmonHelper.InstallAll();

    // --------------------------------------------------------
    // Change UAV velocities halfway through simulation
    // --------------------------------------------------------

    if (!g_useAirSim)
    {
        Simulator::Schedule(Seconds(g_mobilityChangeTime), &ChangeMobility, uavs);
    }
    else
    {
        Simulator::ScheduleNow(&PollAirSimMobility, airSimContext.get());
        Simulator::Schedule(Seconds(g_airSimInitTimeout), &CheckAirSimInitialization, airSimContext.get());
    }

    Simulator::Schedule(Seconds(1.0), &LogNeighbors, uavs, &neighborFile);
    Simulator::ScheduleNow(&RefreshLiveMetricFiles);

    // --------------------------------------------------------
    // Stop simulation
    // --------------------------------------------------------

    Simulator::Stop(
        Seconds(g_simTime));

    std::cout
        << "\n[INFO] Starting simulation...\n";

    Simulator::Run();

    if (airSimContext)
    {
        airSimContext->bridge->Stop();
        airSimContext->log.close();
    }
    neighborFile.close();

    uint64_t appTxPackets = g_packetRecords.size();
uint64_t appRxPackets = 0;
for (const auto& entry : g_packetRecords)
{
    if (entry.second.received)
    {
        ++appRxPackets;
    }
}

const uint64_t appLostPackets =
    (appTxPackets >= appRxPackets) ? appTxPackets - appRxPackets : 0;

const double appPdrPercent =
    (appTxPackets > 0)
        ? 100.0 * static_cast<double>(appRxPackets) /
              static_cast<double>(appTxPackets)
        : 0.0;

const double appLossPercent =
    (appTxPackets > 0)
        ? 100.0 * static_cast<double>(appLostPackets) /
              static_cast<double>(appTxPackets)
        : 0.0;

// One row per application packet.
std::ofstream deliveryFile(OutputPath("packet-delivery.csv"), std::ios::out | std::ios::trunc);
if (!deliveryFile.is_open())
{
    std::cerr << "[ERROR] Could not open packet-delivery.csv\n";
    return 1;
}

deliveryFile
    << "packet_id,source_uav,destination_uav,tx_time_s,rx_time_s,"
       "end_to_end_delay_ms,hop_count,forwarding_path,status\n";

for (const auto& entry : g_packetRecords)
{
    const AppPacketRecord& record = entry.second;
    std::string path = "UAV0";

    for (uint32_t forwarder : record.forwarders)
    {
        path += ">UAV" + std::to_string(forwarder);
    }
    path += ">UAV" + std::to_string(g_numUavs - 1);

    const uint32_t hopCount =
        static_cast<uint32_t>(record.forwarders.size()) + 1;

    deliveryFile << record.sequence << ",0," << (g_numUavs - 1) << ","
                 << std::fixed << std::setprecision(6) << record.txTimeS << ",";

    if (record.received)
    {
        const double delayMs = (record.rxTimeS - record.txTimeS) * 1000.0;
        deliveryFile << record.rxTimeS << "," << delayMs << ",";
    }
    else
    {
        deliveryFile << ",,";
    }

    deliveryFile << hopCount << "," << path << ","
                 << (record.received ? "DELIVERED" : "LOST") << "\n";
}
deliveryFile.close();

// Application-level end-to-end PDR.
std::ofstream pdrFile(OutputPath("pdr-results.csv"), std::ios::out | std::ios::trunc);
if (!pdrFile.is_open())
{
    std::cerr << "[ERROR] Could not open pdr-results.csv\n";
    return 1;
}
pdrFile << "simulation_time_s,tx_packets,rx_packets,pdr_percent\n"
        << std::fixed << std::setprecision(4) << g_simTime << ","
        << appTxPackets << "," << appRxPackets << "," << appPdrPercent << "\n";
pdrFile.close();

// Application-level end-to-end packet loss.
std::ofstream lossFile(OutputPath("packet-loss.csv"), std::ios::out | std::ios::trunc);
if (!lossFile.is_open())
{
    std::cerr << "[ERROR] Could not open packet-loss.csv\n";
    return 1;
}
lossFile << "simulation_time_s,tx_packets,rx_packets,unreceived_packets,"
            "unreceived_percent\n"
         << std::fixed << std::setprecision(4) << g_simTime << ","
         << appTxPackets << "," << appRxPackets << ","
         << appLostPackets << "," << appLossPercent << "\n";
lossFile.close();

// Forwarding-reliability estimate for intermediate UAVs only.
std::ofstream trustFile(OutputPath("trust-scores.csv"), std::ios::out | std::ios::trunc);
if (!trustFile.is_open())
{
    std::cerr << "[ERROR] Could not open trust-scores.csv\n";
    return 1;
}
trustFile << "simulation_time_s,uav_id,role,forward_events,ip_drop_events,observed_events,"
             "forwarding_trust_score_percent,status\n";

for (uint32_t i = 0; i < g_numUavs; ++i)
{
    const bool endpoint = (i == 0 || i == g_numUavs - 1);
    const uint64_t forwarded = g_forwardedByUav[i];
    const uint64_t dropped = g_droppedByUav[i];
    const uint64_t observed = forwarded + dropped;

    trustFile << std::fixed << std::setprecision(4) << g_simTime << "," << i
              << "," << (endpoint ? "ENDPOINT" : "INTERMEDIATE")
              << "," << forwarded << "," << dropped << "," << observed << ",";

    if (endpoint)
    {
        trustFile << "NA,ENDPOINT_NOT_SCORED\n";
    }
    else if (observed == 0)
    {
        trustFile << "NA,NO_TRANSIT_OBSERVATIONS\n";
    }
    else
    {
        const double score =
            100.0 * static_cast<double>(forwarded) /
            static_cast<double>(observed);
        trustFile << std::fixed << std::setprecision(4)
                  << score << ",OBSERVED\n";
    }
}
trustFile.close();

    // --------------------------------------------------------
    // FlowMonitor statistics
    // --------------------------------------------------------

    monitor->CheckForLostPackets();

    FlowMonitor::FlowStatsContainer stats =
        monitor->GetFlowStats();

    uint64_t totalTxPackets = 0;
    uint64_t totalRxPackets = 0;
    uint64_t totalLostPackets = 0;
    uint64_t totalRxBytes = 0;

    double totalDelaySeconds = 0.0;

    for (const auto& flow : stats)
    {
        const FlowMonitor::FlowStats& flowStats =
            flow.second;

        totalTxPackets +=
            flowStats.txPackets;

        totalRxPackets +=
            flowStats.rxPackets;

        totalLostPackets +=
            flowStats.lostPackets;

        totalRxBytes +=
            flowStats.rxBytes;

        totalDelaySeconds +=
            flowStats.delaySum.GetSeconds();
    }

    // --------------------------------------------------------
    // Calculate PDR
    // --------------------------------------------------------

    double pdr = 0.0;

    if (totalTxPackets > 0)
    {
        pdr =
            100.0 *
            static_cast<double>(totalRxPackets) /
            static_cast<double>(totalTxPackets);
    }

    // --------------------------------------------------------
    // Calculate packet loss
    // --------------------------------------------------------

    double packetLoss = 0.0;

    if (totalTxPackets > 0)
    {
        packetLoss =
            100.0 *
            static_cast<double>(
                totalTxPackets - totalRxPackets) /
            static_cast<double>(totalTxPackets);
    }

    // --------------------------------------------------------
    // Calculate average delay
    // --------------------------------------------------------

    double averageDelayMs = 0.0;

    if (totalRxPackets > 0)
    {
        averageDelayMs =
            1000.0 *
            totalDelaySeconds /
            static_cast<double>(totalRxPackets);
    }

    // --------------------------------------------------------
    // Calculate throughput
    // --------------------------------------------------------

    double trafficStart = 5.0;
    double trafficEnd = g_simTime - 1.0;

    double trafficDuration =
        trafficEnd - trafficStart;

    double throughputKbps = 0.0;

    if (trafficDuration > 0.0)
    {
        throughputKbps =
            (static_cast<double>(totalRxBytes) * 8.0) /
            (trafficDuration * 1000.0);
    }

    // --------------------------------------------------------
    // Write summary.csv
    //
    // run_phase2.sh creates results/phase2.
    // --------------------------------------------------------

    std::ofstream summaryFile(
        OutputPath("summary.csv"), std::ios::out | std::ios::trunc);

    if (!summaryFile.is_open())
    {
        std::cerr
            << "[ERROR] Could not open "
            << OutputPath("summary.csv") << "\n";

        Simulator::Destroy();

        return 1;
    }

    summaryFile
        << "metric,value\n";

    summaryFile
        << "test,mobile_aodv_multi_hop\n";

    summaryFile
        << "source_uav,0\n";

    summaryFile
        << "destination_uav,"
        << g_numUavs - 1
        << "\n";

    summaryFile
        << "uav_count,"
        << g_numUavs
        << "\n";

    summaryFile
        << "simulation_time_s,"
        << g_simTime
        << "\n";

    summaryFile
        << "initial_speed_mps,"
        << (g_useAirSim ? "NA_AIRSIM_TELEMETRY" : std::to_string(g_speed))
        << "\n";

    summaryFile
        << "mobility_change_time_s,"
        << g_mobilityChangeTime
        << "\n";

    summaryFile
        << "communication_range_m,"
        << g_neighborRange
        << "\n";

    summaryFile
        << "uav_initial_spacing_m,"
        << (g_useAirSim ? "NA_AIRSIM_TELEMETRY" : "100")
        << "\n";

    summaryFile
        << "tx_packets,"
        << totalTxPackets
        << "\n";

    summaryFile
        << "rx_packets,"
        << totalRxPackets
        << "\n";

    summaryFile
        << "lost_packets,"
        << totalLostPackets
        << "\n";

    summaryFile
        << std::fixed
        << std::setprecision(4);

    summaryFile
        << "packet_delivery_ratio_percent,"
        << pdr
        << "\n";

    summaryFile
        << "packet_loss_percent,"
        << packetLoss
        << "\n";

    summaryFile
        << "average_delay_ms,"
        << averageDelayMs
        << "\n";

    summaryFile
        << "throughput_kbps,"
        << throughputKbps
        << "\n";

    summaryFile << "application_tx_packets," << appTxPackets << "\n";
summaryFile << "application_rx_packets," << appRxPackets << "\n";
summaryFile << "application_lost_packets," << appLostPackets << "\n";
summaryFile << "application_pdr_percent," << appPdrPercent << "\n";
summaryFile << "application_packet_loss_percent," << appLossPercent << "\n";

    summaryFile.close();

    // --------------------------------------------------------
    // Print results
    // --------------------------------------------------------

    std::cout
        << "\n";

    std::cout
        << "====================================================\n";

    std::cout
        << "              SIMULATION RESULTS\n";

    std::cout
        << "====================================================\n";

    std::cout
        << "Test             : Mobile AODV multi-hop\n";

    std::cout
        << "Source           : UAV0\n";

    std::cout
        << "Destination      : UAV"
        << g_numUavs - 1
        << "\n";

    std::cout
        << "Initial spacing  : 100 m\n";

    std::cout
        << "Neighbor range   : "
        << g_neighborRange
        << " m\n";

    std::cout
        << "Initial speed    : "
        << g_speed
        << " m/s\n";

    std::cout
        << "TX packets       : "
        << totalTxPackets
        << "\n";

    std::cout
        << "RX packets       : "
        << totalRxPackets
        << "\n";

    std::cout
        << "Lost packets     : "
        << totalLostPackets
        << "\n";

    std::cout
        << std::fixed
        << std::setprecision(2);

    std::cout
        << "PDR              : "
        << pdr
        << " %\n";

    std::cout
        << "Packet loss      : "
        << packetLoss
        << " %\n";

    std::cout
        << "Average delay    : "
        << averageDelayMs
        << " ms\n";

    std::cout
        << "Throughput       : "
        << throughputKbps
        << " Kbps\n";

    std::cout
        << "\n";

    std::cout
        << "Output files:\n";

    std::cout
        << "  " << OutputPath("summary.csv") << "\n";

    std::cout
        << "  " << OutputPath("uav-phase2.xml") << "\n";

    std::cout
        << "  " << OutputPath("neighbors.csv") << "\n";

    std::cout << "  " << OutputPath("pdr-results.csv") << "\n";
std::cout << "  " << OutputPath("packet-loss.csv") << "\n";
std::cout << "  " << OutputPath("trust-scores.csv") << "\n";
std::cout << "  " << OutputPath("packet-delivery.csv") << "\n";

    if (g_useAirSim)
    {
        std::cout << "  " << OutputPath("airsim-mobility.csv") << "\n";
    }

    std::cout
        << "====================================================\n";

    // --------------------------------------------------------
    // Destroy simulator
    // --------------------------------------------------------

    bool airSimInitializationTimedOut =
        airSimContext != nullptr && airSimContext->initializationTimedOut;
    Simulator::Destroy();

    return airSimInitializationTimedOut ? 2 : 0;
}
