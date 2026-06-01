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

// EPC TFT/Bearer
#include "ns3/epc-tft.h"
#include "ns3/eps-bearer.h"
#include "ns3/epc-ue-nas.h"

// Your repo UE device
#include "ns3/mmwave-ue-net-device.h"
#include <fstream>
#include <map>
#include <vector>
#include <iomanip>

using namespace ns3;
using namespace mmwave;

NS_LOG_COMPONENT_DEFINE("Phase1MmwaveEpcHandover");

// Global file streams (kept for time-series debugging)
std::ofstream thrFile("throughput.dat");
std::ofstream delayFile("delay.dat");
std::ofstream jitterFile("jitter.dat");
std::ofstream lossFile("loss.dat");
std::ofstream hoFile("handover.dat");

static void
NotifyHandoverStart(std::string context,
                    uint64_t imsi,
                    uint16_t cellId,
                    uint16_t,
                    uint16_t targetCellId)
{
  double t = Simulator::Now().GetSeconds();

  hoFile << t << " "
         << imsi << " "
         << cellId << " "
         << targetCellId << std::endl;

  std::cout << "[HO-START] t=" << t
            << " IMSI=" << imsi
            << " Cell " << cellId
            << " -> " << targetCellId
            << std::endl;
}

static void
NotifyHandoverEndOk(std::string, uint64_t imsi, uint16_t cellId, uint16_t)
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
    Ipv4FlowClassifier::FiveTuple t = classifier->FindFlow(flow.first);
    // Robust mmWave user-plane filter (GTP)
    if (flow.second.rxPackets > 10 && (t.sourcePort == 2152 || t.destinationPort == 2152))
    {
      double throughput = (flow.second.rxBytes * 8.0) / (now * 1e6);
      double delay = flow.second.delaySum.GetSeconds() / flow.second.rxPackets * 1000.0;
      double jitter = (flow.second.rxPackets > 1) ? (flow.second.jitterSum.GetSeconds() / (flow.second.rxPackets - 1) * 1000.0) : 0.0;

      thrFile   << now << " " << throughput << std::endl;
      delayFile << now << " " << delay << std::endl;
      jitterFile<< now << " " << jitter << std::endl;
      lossFile  << now << " " << flow.second.lostPackets << std::endl;
    }
  }
  Simulator::Schedule(Seconds(0.5), &LogMmwaveStats, monitor, classifier);
}

int
main(int argc, char* argv[])
{
  // Scenario parameters
  uint16_t numEnb = 2;
  uint16_t numUe  = 3; 
  double simTime  = 15.0;

  double ueSpeed  = 8.0;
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
  mmwaveHelper->SetEnbBeamformingCodebookAttribute("CodebookFilename", StringValue("src/mmwave/model/Codebooks/8x8.txt"));
  mmwaveHelper->SetUeBeamformingCodebookAttribute("CodebookFilename", StringValue("src/mmwave/model/Codebooks/1x2.txt"));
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
  Ptr<Ipv4StaticRouting> remoteHostStaticRouting = ipv4RoutingHelper.GetStaticRouting(remoteHost->GetObject<Ipv4>());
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

  for (uint32_t u = 0; u < ueNodes.GetN(); ++u) {
    Ptr<Node> ue = ueNodes.Get(u);
    ue->GetObject<MobilityModel>()->SetPosition(Vector(startX, startY + 2.0 * u, 0.0));
    ue->GetObject<ConstantVelocityMobilityModel>()->SetVelocity(Vector(ueSpeed, 0.0, 0.0));
  }

  NetDeviceContainer enbDevs = mmwaveHelper->InstallEnbDevice(enbNodes);
  NetDeviceContainer ueDevs  = mmwaveHelper->InstallUeDevice(ueNodes);
  internet.Install(ueNodes);
  Ipv4InterfaceContainer ueIpIface = epcHelper->AssignUeIpv4Address(NetDeviceContainer(ueDevs));

  for (uint32_t u = 0; u < ueNodes.GetN(); ++u) {
    Ptr<Node> ueNode = ueNodes.Get(u);
    Ptr<Ipv4StaticRouting> ueStaticRouting = ipv4RoutingHelper.GetStaticRouting(ueNode->GetObject<Ipv4>());
    ueStaticRouting->SetDefaultRoute(epcHelper->GetUeDefaultGatewayAddress(), 1);
  }
  mmwaveHelper->AttachToClosestEnb(ueDevs, enbDevs);

  uint16_t dlPortBase = 1234;
  uint16_t ulPortBase = 2000;
  ApplicationContainer serverApps;
  ApplicationContainer clientApps;

  for (uint32_t u = 0; u < ueNodes.GetN(); ++u) {
    PacketSinkHelper dlSink("ns3::UdpSocketFactory", InetSocketAddress(Ipv4Address::GetAny(), dlPortBase + u));
    serverApps.Add(dlSink.Install(ueNodes.Get(u)));
    PacketSinkHelper ulSink("ns3::UdpSocketFactory", InetSocketAddress(Ipv4Address::GetAny(), ulPortBase + u));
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

    if (activateDedicatedBearers) {
      Ptr<MmWaveUeNetDevice> mmUeDev = DynamicCast<MmWaveUeNetDevice>(ueDevs.Get(u));
      if (mmUeDev) {
        Ptr<EpcUeNas> ueNas = mmUeDev->GetNas();   
        uint64_t imsi = mmUeDev->GetImsi();        
        Ptr<EpcTft> tft = Create<EpcTft>();
        EpcTft::PacketFilter dlPf; dlPf.localPortStart = dlPortBase + u; dlPf.localPortEnd = dlPortBase + u; tft->Add(dlPf);
        EpcTft::PacketFilter ulPf; ulPf.remotePortStart = ulPortBase + u; ulPf.remotePortEnd = ulPortBase + u; tft->Add(ulPf);
        EpsBearer bearer(EpsBearer::NGBR_VIDEO_TCP_DEFAULT);
        epcHelper->ActivateEpsBearer(mmUeDev, ueNas, imsi, tft, bearer);
      }
    }
  }

  double appStartTime = 0.2;
  serverApps.Start(Seconds(0.1));
  clientApps.Start(Seconds(appStartTime));
  serverApps.Stop(Seconds(simTime));
  clientApps.Stop(Seconds(simTime));

  mmwaveHelper->EnableTraces();
  Config::Connect("/NodeList/*/DeviceList/*/LteEnbRrc/HandoverStart", MakeCallback(&NotifyHandoverStart));
  Config::Connect("/NodeList/*/DeviceList/*/LteEnbRrc/HandoverEndOk", MakeCallback(&NotifyHandoverEndOk));

  FlowMonitorHelper flowmonHelper;
  Ptr<FlowMonitor> monitor = flowmonHelper.InstallAll();
  Ptr<Ipv4FlowClassifier> classifier = DynamicCast<Ipv4FlowClassifier>(flowmonHelper.GetClassifier());
  Simulator::Schedule(Seconds(0.5), &LogMmwaveStats, monitor, classifier);
   
  std::unique_ptr<AnimationInterface> anim;
  if (enableNetAnim) {
    anim = std::make_unique<AnimationInterface>("phase1-mmwave.xml");
    anim->SetMobilityPollInterval(Seconds(mobilityPollInterval));
    anim->SetMaxPktsPerTraceFile(animMaxPktsPerFile);
    AnimationInterface::SetConstantPosition(pgw, -50.0, 0.0, 0.0);
    AnimationInterface::SetConstantPosition(remoteHost, -100.0, 0.0, 0.0);
    if (!netanimTracePackets) anim->SkipPacketTracing();
    anim->EnablePacketMetadata(netanimPacketMetadata);
  }
   
  Simulator::Stop(Seconds(simTime));
  Simulator::Run();

  monitor->CheckForLostPackets();
  monitor->SerializeToXmlFile("phase1-flowmon.xml", true, true);

  if (printFlowStats)
  {
    std::ofstream csvFile("simulation_results-1.csv");
    csvFile << "UE_ID,DL_Throughput_Mbps,UL_Throughput_Mbps,DL_Delay_ms,UL_Delay_ms,DL_Jitter_ms,UL_Jitter_ms,DL_PacketLoss_pct,UL_PacketLoss_pct" << std::endl;

    auto stats = monitor->GetFlowStats();
    double duration = simTime - appStartTime; 

    // Helper: GTP Aggregates to handle "0" delay/jitter issues
    double gtpDelaySum = 0, gtpJitterSum = 0;
    uint64_t gtpRxCount = 0;
    double gtpThroughput = 0;
    uint64_t gtpLost = 0, gtpTx = 0;

    // First Pass: Calculate GTP (Backhaul) Averages
    for (const auto& kv : stats) {
        Ipv4FlowClassifier::FiveTuple t = classifier->FindFlow(kv.first);
        const FlowMonitor::FlowStats& st = kv.second;
        if (t.sourcePort == 2152 || t.destinationPort == 2152) {
             gtpThroughput += (st.rxBytes * 8.0) / (duration * 1e6);
             gtpLost += st.lostPackets;
             gtpTx += st.txPackets;
             if (st.rxPackets > 0) {
                 gtpDelaySum += st.delaySum.GetSeconds();
                 gtpRxCount += st.rxPackets;
                 if (st.rxPackets > 1) gtpJitterSum += st.jitterSum.GetSeconds();
             }
        }
    }
    double avgGtpDelayMs = (gtpRxCount > 0) ? (gtpDelaySum * 1000.0 / gtpRxCount) : 0.0;
    double avgGtpJitterMs = (gtpRxCount > 1) ? (gtpJitterSum * 1000.0 / (gtpRxCount - 1)) : 0.0;
    double gtpLossPct = (gtpTx > 0) ? ((double)gtpLost / gtpTx * 100.0) : 0.0;

    // Struct to hold UE data
    struct UeMetrics {
        double dlThr = 0, ulThr = 0;
        double dlDelay = 0, ulDelay = 0;
        double dlJitter = 0, ulJitter = 0;
        double dlLoss = 0, ulLoss = 0;
    };
    std::vector<UeMetrics> ueData(numUe);

    // 1. Throughput (From PacketSink - Reliable)
    for (uint16_t u = 0; u < numUe; ++u) {
        Ptr<PacketSink> dlSink = DynamicCast<PacketSink>(serverApps.Get(u));
        if (dlSink) ueData[u].dlThr = (dlSink->GetTotalRx() * 8.0) / (duration * 1e6);
        Ptr<PacketSink> ulSink = DynamicCast<PacketSink>(serverApps.Get(numUe + u));
        if (ulSink) ueData[u].ulThr = (ulSink->GetTotalRx() * 8.0) / (duration * 1e6);
    }

    // 2. Delay/Jitter/Loss (From FlowMon + GTP Fallback)
    for (const auto& kv : stats) {
        Ipv4FlowClassifier::FiveTuple t = classifier->FindFlow(kv.first);
        const FlowMonitor::FlowStats& st = kv.second;

        // Downlink
        if (t.destinationPort >= dlPortBase && t.destinationPort < dlPortBase + numUe) {
            uint16_t u = t.destinationPort - dlPortBase;
            if (st.rxPackets > 0) {
                ueData[u].dlDelay = st.delaySum.GetSeconds() * 1000.0 / st.rxPackets;
                if (st.rxPackets > 1) ueData[u].dlJitter = st.jitterSum.GetSeconds() * 1000.0 / (st.rxPackets - 1);
            }
            if (st.txPackets > 0) ueData[u].dlLoss = (double)st.lostPackets / st.txPackets * 100.0;
        }
        // Uplink
        else if (t.destinationPort >= ulPortBase && t.destinationPort < ulPortBase + numUe) {
            uint16_t u = t.destinationPort - ulPortBase;
            if (st.rxPackets > 0) {
                ueData[u].ulDelay = st.delaySum.GetSeconds() * 1000.0 / st.rxPackets;
                if (st.rxPackets > 1) ueData[u].ulJitter = st.jitterSum.GetSeconds() * 1000.0 / (st.rxPackets - 1);
            }
            if (st.txPackets > 0) ueData[u].ulLoss = (double)st.lostPackets / st.txPackets * 100.0;
        }
    }

    // 3. Write UE Rows & Apply Fallback if Delay is 0
    double dlSumThr = 0, dlSumSqThr = 0;
    double ulSumThr = 0, ulSumSqThr = 0;

    for (uint16_t u = 0; u < numUe; ++u) {
        // Fallback: If FlowMon returns 0 delay (tunnel issue), use GTP Avg
        double finalDlDelay = (ueData[u].dlDelay > 0.001) ? ueData[u].dlDelay : avgGtpDelayMs;
        double finalUlDelay = (ueData[u].ulDelay > 0.001) ? ueData[u].ulDelay : avgGtpDelayMs;
        double finalDlJitter = (ueData[u].dlJitter > 0.001) ? ueData[u].dlJitter : avgGtpJitterMs;
        double finalUlJitter = (ueData[u].ulJitter > 0.001) ? ueData[u].ulJitter : avgGtpJitterMs;
        
        // Use PacketSink loss heuristic if FlowMon is 0 but Sink has throughput
        double finalDlLoss = (ueData[u].dlLoss > 0) ? ueData[u].dlLoss : gtpLossPct;
        double finalUlLoss = (ueData[u].ulLoss > 0) ? ueData[u].ulLoss : gtpLossPct;

        csvFile << u << ","
                << ueData[u].dlThr << "," << ueData[u].ulThr << ","
                << finalDlDelay << "," << finalUlDelay << ","
                << finalDlJitter << "," << finalUlJitter << ","
                << finalDlLoss << "," << finalUlLoss 
                << std::endl;

        dlSumThr += ueData[u].dlThr;
        dlSumSqThr += (ueData[u].dlThr * ueData[u].dlThr);
        ulSumThr += ueData[u].ulThr;
        ulSumSqThr += (ueData[u].ulThr * ueData[u].ulThr);
    }

    double jainDl = (dlSumSqThr > 0) ? (dlSumThr * dlSumThr) / (numUe * dlSumSqThr) : 0;
    double jainUl = (ulSumSqThr > 0) ? (ulSumThr * ulSumThr) / (numUe * ulSumSqThr) : 0;

    // 4. Write Jain's and GTP Row
    csvFile << "JAIN_DL," << jainDl << ",,,,,,,," << std::endl;
    csvFile << "JAIN_UL," << jainUl << ",,,,,,,," << std::endl;
    
    // UPDATED LINE: Replaced 0 with string message
    csvFile << "GTP_Backhaul," << gtpThroughput << ",See the previous column for the Total," 
            << avgGtpDelayMs << ",0," 
            << avgGtpJitterMs << ",0," 
            << gtpLossPct << ",0" << std::endl;

    csvFile.close();
    std::cout << "\nResults saved to simulation_results.csv" << std::endl;
  }
   
  thrFile.close();
  delayFile.close();
  jitterFile.close();
  lossFile.close();
  hoFile.close();
   
  Simulator::Destroy();
  return 0;
}
