/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil; -*- */
#include "ns3/applications-module.h"
#include "ns3/command-line.h"
#include "ns3/core-module.h"
#include "ns3/flow-monitor-helper.h"
#include "ns3/ipv4-flow-classifier.h"
#include "ns3/internet-module.h"
#include "ns3/mobility-module.h"
#include "ns3/mmwave-helper.h"
#include "ns3/mmwave-point-to-point-epc-helper.h"
#include "ns3/netanim-module.h"
#include "ns3/point-to-point-helper.h"
#include "ns3/network-module.h"

#include <iomanip> 
#include <map>
#include <fstream>
#include <vector>

// EPC TFT/Bearer
#include "ns3/epc-tft.h"
#include "ns3/eps-bearer.h"
#include "ns3/epc-ue-nas.h"

// Your repo UE device
#include "ns3/mmwave-ue-net-device.h"

using namespace ns3;
using namespace mmwave;

NS_LOG_COMPONENT_DEFINE("Phase1MmwaveEpcHandover");

// Global file streams
std::ofstream metricsCsv("mmwave_time_series.csv"); 
std::ofstream hoFile("handover.csv");

static void
NotifyHandoverStart(std::string context,
                    uint64_t imsi,
                    uint16_t cellId,
                    uint16_t rnti,
                    uint16_t targetCellId)
{
  double t = Simulator::Now().GetSeconds();

  // Console Debug
  std::cout << "[HO-START] t=" << t
            << " IMSI=" << imsi
            << " Cell " << cellId
            << " -> " << targetCellId
            << std::endl;

  // File Write
  if (hoFile.is_open()) {
      hoFile << t << ","
             << imsi << ","
             << cellId << ","
             << targetCellId << std::endl; 
      hoFile.flush(); 
  }
}

static void
NotifyHandoverEndOk(std::string context, uint64_t imsi, uint16_t cellId, uint16_t rnti)
{
  std::cout << Simulator::Now().GetSeconds()
            << "s HO-END-OK IMSI=" << imsi
            << " newCellId=" << cellId
            << std::endl;
}

void
LogMmwaveStats(Ptr<FlowMonitor> monitor,
               Ptr<Ipv4FlowClassifier> classifier)
{
  monitor->CheckForLostPackets();
  auto stats = monitor->GetFlowStats();

  double now = Simulator::Now().GetSeconds();

  for (auto &flow : stats)
  {
    Ipv4FlowClassifier::FiveTuple t =
        classifier->FindFlow(flow.first);

    // Robust mmWave user-plane filter (GTP traffic on port 2152)
    if (flow.second.rxPackets > 100 &&
        (t.sourcePort == 2152 || t.destinationPort == 2152))
    {
      double throughput =
          (flow.second.rxBytes * 8.0) / (now * 1e6);

      double delay =
          flow.second.delaySum.GetSeconds() /
          flow.second.rxPackets * 1000.0;

      double jitter =
          (flow.second.rxPackets > 1)
              ? (flow.second.jitterSum.GetSeconds() /
                 (flow.second.rxPackets - 1) * 1000.0)
              : 0.0;

      if (metricsCsv.is_open()) {
          metricsCsv << now << ","
                     << throughput << ","
                     << delay << ","
                     << jitter << ","
                     << flow.second.lostPackets
                     << std::endl;
      }
    }
  }

  Simulator::Schedule(Seconds(0.5),
                      &LogMmwaveStats,
                      monitor,
                      classifier);
}

int
main(int argc, char* argv[])
{
  uint16_t numEnb = 2;
  uint16_t numUe  = 3;   
  double simTime  = 15.0;

  // INCREASED SPEED TO FORCE HANDOVER
  double ueSpeed  = 20.0; 
  double enbDist  = 200.0;
  double startX   = 30.0;
  double startY   = 0.0;

  double interPacketIntervalUs = 50.0;
  bool harqEnabled = true;
  bool rlcAmEnabled = false;

  bool printFlowStats = true;
  bool enableNetAnim = true;

  bool netanimTracePackets = false;
  bool netanimPacketMetadata = false;
  double mobilityPollInterval = 1.0;
  uint32_t animMaxPktsPerFile = 50000;

  bool activateDedicatedBearers = true;

  CommandLine cmd;
  cmd.AddValue("numUe", "Number of UEs (2..5 recommended)", numUe);
  cmd.AddValue("simTime", "Simulation time [s]", simTime);
  cmd.AddValue("ueSpeed", "UE speed [m/s]", ueSpeed);
  cmd.AddValue("enbDist", "Distance between eNBs [m]", enbDist);
  cmd.AddValue("ipiUs", "UDP inter-packet interval [us]", interPacketIntervalUs);

  cmd.AddValue("printFlowStats", "Print FlowMonitor summary at end", printFlowStats);
  cmd.AddValue("enableNetAnim", "Enable NetAnim XML generation", enableNetAnim);
  cmd.AddValue("netanimTracePackets", "Trace packets in NetAnim (very large files)", netanimTracePackets);
  cmd.AddValue("netanimPacketMetadata", "Write packet metadata in NetAnim", netanimPacketMetadata);
  cmd.AddValue("mobilityPollInterval", "NetAnim mobility poll interval [s]", mobilityPollInterval);
  cmd.AddValue("animMaxPktsPerFile", "Max packets per NetAnim XML file", animMaxPktsPerFile);
  cmd.AddValue("activateDedicatedBearers", "Activate dedicated EPS bearers with TFT", activateDedicatedBearers);
  cmd.Parse(argc, argv);

  Config::SetDefault("ns3::MmWaveHelper::RlcAmEnabled", BooleanValue(rlcAmEnabled));
  Config::SetDefault("ns3::MmWaveHelper::HarqEnabled", BooleanValue(harqEnabled));
  Config::SetDefault("ns3::MmWaveFlexTtiMacScheduler::HarqEnabled", BooleanValue(harqEnabled));
  Config::SetDefault("ns3::LteRlcAm::ReportBufferStatusTimer", TimeValue(MicroSeconds(100.0)));
  Config::SetDefault("ns3::LteRlcUmLowLat::ReportBufferStatusTimer", TimeValue(MicroSeconds(100.0)));

  Ptr<MmWaveHelper> mmwaveHelper = CreateObject<MmWaveHelper>();
  mmwaveHelper->SetSchedulerType("ns3::MmWaveFlexTtiMacScheduler");

  Ptr<MmWavePointToPointEpcHelper> epcHelper = CreateObject<MmWavePointToPointEpcHelper>();
  mmwaveHelper->SetEpcHelper(epcHelper);
  mmwaveHelper->SetHarqEnabled(harqEnabled);

  mmwaveHelper->SetBeamformingModelType("ns3::MmWaveCodebookBeamforming");
  mmwaveHelper->SetEnbBeamformingCodebookAttribute(
      "CodebookFilename", StringValue("src/mmwave/model/Codebooks/8x8.txt"));
  mmwaveHelper->SetUeBeamformingCodebookAttribute(
      "CodebookFilename", StringValue("src/mmwave/model/Codebooks/1x2.txt"));
  mmwaveHelper->SetEnbPhasedArrayModelAttribute("NumRows", UintegerValue(8));
  mmwaveHelper->SetEnbPhasedArrayModelAttribute("NumColumns", UintegerValue(8));
  mmwaveHelper->SetUePhasedArrayModelAttribute("NumRows", UintegerValue(1));
  mmwaveHelper->SetUePhasedArrayModelAttribute("NumColumns", UintegerValue(2));

  Ptr<Node> pgw = epcHelper->GetPgwNode();

  NodeContainer remoteHostContainer;
  remoteHostContainer.Create(1);
  Ptr<Node> remoteHost = remoteHostContainer.Get(0);

  InternetStackHelper internet;
  internet.Install(remoteHostContainer);

  PointToPointHelper p2ph;
  p2ph.SetDeviceAttribute("DataRate", DataRateValue(DataRate("100Gb/s")));
  p2ph.SetDeviceAttribute("Mtu", UintegerValue(1500));
  p2ph.SetChannelAttribute("Delay", TimeValue(Seconds(0.010)));

  NetDeviceContainer internetDevices = p2ph.Install(pgw, remoteHost);

  Ipv4AddressHelper ipv4h;
  ipv4h.SetBase("1.0.0.0", "255.0.0.0");
  Ipv4InterfaceContainer internetIpIfaces = ipv4h.Assign(internetDevices);
  Ipv4Address remoteHostAddr = internetIpIfaces.GetAddress(1);

  Ipv4StaticRoutingHelper ipv4RoutingHelper;
  Ptr<Ipv4StaticRouting> remoteHostStaticRouting =
      ipv4RoutingHelper.GetStaticRouting(remoteHost->GetObject<Ipv4>());
  remoteHostStaticRouting->AddNetworkRouteTo(Ipv4Address("7.0.0.0"), Ipv4Mask("255.0.0.0"), 1);

  NodeContainer enbNodes;
  NodeContainer ueNodes;
  enbNodes.Create(numEnb);
  ueNodes.Create(numUe);
  
  MobilityHelper enbMobility;
  Ptr<ListPositionAllocator> enbPos = CreateObject<ListPositionAllocator>();
  enbPos->Add(Vector(0.0, 0.0, 0.0));
  enbPos->Add(Vector(enbDist, 0.0, 0.0));
  enbMobility.SetMobilityModel("ns3::ConstantPositionMobilityModel");
  enbMobility.SetPositionAllocator(enbPos);
  enbMobility.Install(enbNodes);

  MobilityHelper ueMobility;
  ueMobility.SetMobilityModel("ns3::ConstantVelocityMobilityModel");
  ueMobility.Install(ueNodes);

  for (uint32_t u = 0; u < ueNodes.GetN(); ++u)
  {
    Ptr<Node> ue = ueNodes.Get(u);
    ue->GetObject<MobilityModel>()->SetPosition(Vector(startX, startY + 2.0 * u, 0.0));
    ue->GetObject<ConstantVelocityMobilityModel>()->SetVelocity(Vector(ueSpeed, 0.0, 0.0));
  }

  NetDeviceContainer enbDevs = mmwaveHelper->InstallEnbDevice(enbNodes);
  NetDeviceContainer ueDevs  = mmwaveHelper->InstallUeDevice(ueNodes);

  internet.Install(ueNodes);
  Ipv4InterfaceContainer ueIpIface = epcHelper->AssignUeIpv4Address(NetDeviceContainer(ueDevs));

  for (uint32_t u = 0; u < ueNodes.GetN(); ++u)
  {
    Ptr<Node> ueNode = ueNodes.Get(u);
    Ptr<Ipv4StaticRouting> ueStaticRouting =
        ipv4RoutingHelper.GetStaticRouting(ueNode->GetObject<Ipv4>());
    ueStaticRouting->SetDefaultRoute(epcHelper->GetUeDefaultGatewayAddress(), 1);
  }

  mmwaveHelper->AttachToClosestEnb(ueDevs, enbDevs);

  uint16_t dlPortBase = 1234;
  uint16_t ulPortBase = 2000;

  ApplicationContainer serverApps;
  ApplicationContainer clientApps;

  for (uint32_t u = 0; u < ueNodes.GetN(); ++u)
  {
    PacketSinkHelper dlSink("ns3::UdpSocketFactory",
                            InetSocketAddress(Ipv4Address::GetAny(), dlPortBase + u));
    serverApps.Add(dlSink.Install(ueNodes.Get(u)));

    PacketSinkHelper ulSink("ns3::UdpSocketFactory",
                            InetSocketAddress(Ipv4Address::GetAny(), ulPortBase + u));
    serverApps.Add(ulSink.Install(remoteHost));

    UdpClientHelper dlClient(ueIpIface.GetAddress(u), dlPortBase + u);
    dlClient.SetAttribute("Interval", TimeValue(MicroSeconds(interPacketIntervalUs)));
    dlClient.SetAttribute("MaxPackets", UintegerValue(0xFFFFFFFF));
    dlClient.SetAttribute("PacketSize", UintegerValue(1400));
    clientApps.Add(dlClient.Install(remoteHost));

    UdpClientHelper ulClient(remoteHostAddr, ulPortBase + u);
    ulClient.SetAttribute("Interval", TimeValue(MicroSeconds(interPacketIntervalUs)));
    ulClient.SetAttribute("MaxPackets", UintegerValue(0xFFFFFFFF));
    ulClient.SetAttribute("PacketSize", UintegerValue(1400));
    clientApps.Add(ulClient.Install(ueNodes.Get(u)));

    if (activateDedicatedBearers)
    {
      Ptr<MmWaveUeNetDevice> mmUeDev = DynamicCast<MmWaveUeNetDevice>(ueDevs.Get(u));
      NS_ABORT_MSG_IF(mmUeDev == nullptr, "UE device is not MmWaveUeNetDevice");

      Ptr<EpcUeNas> ueNas = mmUeDev->GetNas();   
      uint64_t imsi = mmUeDev->GetImsi();        

      Ptr<EpcTft> tft = Create<EpcTft>();

      EpcTft::PacketFilter dlPf;
      dlPf.localPortStart = dlPortBase + u;
      dlPf.localPortEnd   = dlPortBase + u;
      tft->Add(dlPf);

      EpcTft::PacketFilter ulPf;
      ulPf.remotePortStart = ulPortBase + u;
      ulPf.remotePortEnd   = ulPortBase + u;
      tft->Add(ulPf);

      EpsBearer bearer(EpsBearer::NGBR_VIDEO_TCP_DEFAULT);
      epcHelper->ActivateEpsBearer(mmUeDev, ueNas, imsi, tft, bearer); 
    }
  }

  serverApps.Start(Seconds(0.1));
  clientApps.Start(Seconds(0.2));
  serverApps.Stop(Seconds(simTime));
  clientApps.Stop(Seconds(simTime));

  // Init CSV headers
  if (hoFile.is_open()) {
      hoFile << "Time_s,IMSI,SourceCell,TargetCell" << std::endl;
  }
  if (metricsCsv.is_open()) {
      metricsCsv << "Time_s,Throughput_Mbps,Delay_ms,Jitter_ms,PacketLoss" << std::endl;
  }

  mmwaveHelper->EnableTraces();

  // ONLY connect to LteEnbRrc (Safe Path)
  Config::Connect("/NodeList/*/DeviceList/*/LteEnbRrc/HandoverStart",
                  MakeCallback(&NotifyHandoverStart));
  Config::Connect("/NodeList/*/DeviceList/*/LteEnbRrc/HandoverEndOk",
                  MakeCallback(&NotifyHandoverEndOk));
                  
  FlowMonitorHelper flowmonHelper;
  Ptr<FlowMonitor> monitor = flowmonHelper.InstallAll();
  Ptr<Ipv4FlowClassifier> classifier =
        DynamicCast<Ipv4FlowClassifier>(flowmonHelper.GetClassifier());
  Simulator::Schedule(Seconds(0.5),
                    &LogMmwaveStats,
                    monitor,
                    classifier);
  
  // FIX: Robust Mobility (C++20 compliant)
  for (NodeList::Iterator i = NodeList::Begin(); i != NodeList::End(); ++i)
  {
      Ptr<Node> node = *i;
      if (!node->GetObject<MobilityModel>()) 
      {
          MobilityHelper mob;
          mob.SetMobilityModel("ns3::ConstantPositionMobilityModel");
          mob.Install(node);
      }
  }

  std::unique_ptr<AnimationInterface> anim;
  if (enableNetAnim)
  {
    anim = std::make_unique<AnimationInterface>("phase1-mmwave.xml");
    anim->SetMobilityPollInterval(Seconds(mobilityPollInterval));
    anim->SetMaxPktsPerTraceFile(animMaxPktsPerFile);

    if (pgw) AnimationInterface::SetConstantPosition(pgw, -50.0, 0.0, 0.0);
    if (remoteHost) AnimationInterface::SetConstantPosition(remoteHost, -100.0, 0.0, 0.0);

    if (!netanimTracePackets)
    {
      anim->SkipPacketTracing(); 
      anim->EnablePacketMetadata(netanimPacketMetadata);
    }
    else
    {
      anim->EnablePacketMetadata(netanimPacketMetadata);
    }
  }
  
  Simulator::Stop(Seconds(simTime));
  Simulator::Run();

  monitor->CheckForLostPackets();
  monitor->SerializeToXmlFile("phase1-flowmon.xml", true, true);

  std::ofstream finalCsv("final_consolidated_results.csv");
  finalCsv << "Description,Throughput_Mbps,TxPackets,RxPackets,LostPackets" << std::endl;

  if (printFlowStats)
  {
    auto stats = monitor->GetFlowStats();
    
    std::cout << "\n=== Consolidated Simulation Results ===\n";
    std::cout << std::left << std::setw(35) << "Description of Event"
              << std::setw(18) << "Throughput"
              << std::setw(15) << "Tx/Rx/Lost"
              << std::endl;
    std::cout << std::string(70, '-') << std::endl;

    std::map<FlowId, FlowMonitor::FlowStats> sortedStats(stats.begin(), stats.end());

    for (const auto& kv : sortedStats)
    {
      FlowId fid = kv.first;
      const FlowMonitor::FlowStats& st = kv.second;
      Ipv4FlowClassifier::FiveTuple t = classifier->FindFlow(fid);

      double duration = (st.timeLastRxPacket.GetSeconds() - st.timeFirstTxPacket.GetSeconds());
      double thrMbps = (duration > 0) ? (st.rxBytes * 8.0 / duration / 1e6) : 0.0;
      
      // --- NEW: Variable to hold the corrected Rx count ---
      uint64_t trueRxPackets = st.rxPackets; 
      uint32_t pktSize = 1400; // Your configured packet size
      // ----------------------------------------------------

      std::stringstream ssSrc, ssDst;
      ssSrc << t.sourceAddress;
      std::string srcIp = ssSrc.str();
      ssDst << t.destinationAddress;
      std::string dstIp = ssDst.str();
      
      std::string desc = "Unknown Flow";
      
      if (t.destinationPort == 2152 || t.sourcePort == 2152) {
          desc = "Total Backhaul Traffic (GTP)";
      } 
      else if (srcIp.find("11.0.0.") == 0) {
          if (t.sourceAddress < t.destinationAddress) desc = "Handover Setup (X2)";
          else desc = "Handover Response (X2)";
      }
      else if (srcIp.find("1.0.") == 0 && dstIp.find("7.0.") == 0) {
          // Downlink: RemoteHost -> UE
          uint8_t lastByte = (uint8_t)(t.destinationAddress.Get() & 0xFF); 
          int ueNum = lastByte - 2; 
          desc = "Downlink App Data (UE " + std::to_string(ueNum) + ")";
          
          if (ueNum >= 0 && ueNum < numUe) {
             Ptr<PacketSink> sink = DynamicCast<PacketSink>(serverApps.Get(ueNum));
             if (sink) {
                 double rxBytes = sink->GetTotalRx();
                 thrMbps = (rxBytes * 8.0) / (simTime * 1e6); 
                 // --- NEW: Calculate packets from App Layer ---
                 trueRxPackets = (uint64_t)(rxBytes / pktSize);
                 // ---------------------------------------------
             }
          }
      }
      else if (srcIp.find("7.0.") == 0 && dstIp.find("1.0.") == 0) {
          // Uplink: UE -> RemoteHost
          uint8_t lastByte = (uint8_t)(t.sourceAddress.Get() & 0xFF);
          int ueNum = lastByte - 2; 
          desc = "Uplink App Data (UE " + std::to_string(ueNum) + ")";

          if (ueNum >= 0 && ueNum < numUe) {
             Ptr<PacketSink> sink = DynamicCast<PacketSink>(serverApps.Get(numUe + ueNum));
             if (sink) {
                 double rxBytes = sink->GetTotalRx();
                 thrMbps = (rxBytes * 8.0) / (simTime * 1e6); 
                 // --- NEW: Calculate packets from App Layer ---
                 trueRxPackets = (uint64_t)(rxBytes / pktSize);
                 // ---------------------------------------------
             }
          }
      }

      std::stringstream tputStr, statsStr;
      tputStr << std::fixed << std::setprecision(2) << thrMbps << " Mbps";
      
      // --- CHANGED: Use trueRxPackets instead of st.rxPackets ---
      statsStr << st.txPackets << "/" << trueRxPackets << "/" << st.lostPackets;
      // ----------------------------------------------------------

      std::cout << std::left << std::setw(35) << desc
                << std::setw(18) << tputStr.str()
                << std::setw(15) << statsStr.str()
                << std::endl;

      finalCsv << desc << "," << thrMbps << "," 
               << st.txPackets << "," << trueRxPackets << "," << st.lostPackets 
               << std::endl;
    }
  }
  
  metricsCsv.close();
  hoFile.close();
  finalCsv.close();
  
  Simulator::Destroy();
  return 0;
}
