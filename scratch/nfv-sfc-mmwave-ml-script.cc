#include "ns3/core-module.h"
#include "ns3/network-module.h"
#include "ns3/internet-module.h"
#include "ns3/point-to-point-module.h"
#include "ns3/applications-module.h"
#include "ns3/flow-monitor-module.h"
#include "ns3/mobility-module.h"
#include "ns3/command-line.h"
#include "ns3/config-store-module.h"
#include "ns3/seq-ts-size-header.h"

// mmWave
#include "ns3/mmwave-helper.h"
#include "ns3/mmwave-point-to-point-epc-helper.h"

#include <iostream>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>

using namespace ns3;
using namespace mmwave;

NS_LOG_COMPONENT_DEFINE("VnfSfcMmwave");

// Per-VNF instance counters
static uint32_t gFwDlInst  = 1, gDpiDlInst = 1, gUpfDlInst = 1;
static uint32_t gFwUlInst  = 1, gDpiUlInst = 1, gUpfUlInst = 1;
static const uint32_t gMinVnf = 1;
static const uint32_t gMaxVnf = 5;

static const double gScaleCooldownS = 0.2;
static double gLastScaleDlS = 0.0;

// Synthetic model variables
static const double gCpuCapMbpsDl = 300.0;
static const double gCpuCapMbpsUl = 300.0;
static const double gCpuMaxDelayMsDl = 10.0;
static const double gCpuMaxDelayMsUl = 12.0;

static const double gCpuDropThresholdDl = 0.2;
static const double gCpuDropThresholdUl = 0.2;
static uint64_t gCpuDropsDl = 0;
static uint64_t gCpuDropsUl = 0;

static const double gFwCapDl  = 220.0, gFwCapUl  = 200.0;
static const double gDpiCapDl = 140.0, gDpiCapUl = 120.0;
static const double gUpfCapDl = 180.0, gUpfCapUl = 160.0;

static const double gFwBaseMs  = 0.10, gFwJitterMs  = 0.10;
static const double gDpiBaseMs = 0.20, gDpiJitterMs = 0.25;
static const double gUpfBaseMs = 0.15, gUpfJitterMs = 0.15;

static Ptr<FlowMonitor> gMonitor;
static FlowMonitorHelper gFmh;
static Ptr<NormalRandomVariable> gJitterRv = CreateObject<NormalRandomVariable>();

static Ipv4Address gUeAddr;
static Ipv4Address gRemoteHostAddr;
static uint16_t gDlPort = 1234;
static uint16_t gUlPort = 2000;

static Ptr<PacketSink> gDlSinkApp;
static Ptr<PacketSink> gUlSinkApp;
static uint32_t gAppPktSize = 4096;

static uint64_t gDlRxPktsInt = 0, gUlRxPktsInt = 0;
static uint64_t gDlTxPktsInt = 0, gUlTxPktsInt = 0;
static double gDlDelaySumMsInt = 0.0, gUlDelaySumMsInt = 0.0;
static double gDlJitterSumMsInt = 0.0, gUlJitterSumMsInt = 0.0;

static bool gDlHasPrevDelay = false, gUlHasPrevDelay = false;
static double gDlPrevDelayMs = 0.0, gUlPrevDelayMs = 0.0;

static Ipv4InterfaceContainer gIfPgwFw;
static Ipv4InterfaceContainer gIfFwNat;
static Ipv4InterfaceContainer gIfNatRh;
static Ptr<Node> gFwNode;

// Helper functions
static void EnableIpForwarding(Ptr<Node> n) {
  n->GetObject<Ipv4>()->SetAttribute("IpForward", BooleanValue(true));
}
static void SetDefaultRoute(Ptr<Node> n, Ipv4Address nextHop, uint32_t outIf) {
  Ipv4StaticRoutingHelper rh;
  Ptr<Ipv4StaticRouting> s = rh.GetStaticRouting(n->GetObject<Ipv4>());
  s->SetDefaultRoute(nextHop, outIf);
}
static void AddStaticRoute(Ptr<Node> n, Ipv4Address network, Ipv4Mask mask, Ipv4Address nextHop, uint32_t outIf) {
  Ipv4StaticRoutingHelper rh;
  Ptr<Ipv4StaticRouting> s = rh.GetStaticRouting(n->GetObject<Ipv4>());
  s->AddNetworkRouteTo(network, mask, nextHop, outIf);
}
static double CpuLoad(double mbps, double capPerInst, uint32_t inst) {
  if (inst == 0 || capPerInst <= 0) return 0.0;
  return mbps / (capPerInst * inst);
}
static double CpuDelayMsFromLoad(double load, double baseMs) {
  if (load < 0) load = 0;
  return baseMs * (1.0 + load);
}
static double CpuJitterMsFromLoad(double load, double jitterMax) {
  if (load <= 0) return 0.0;
  return std::abs(gJitterRv->GetValue()) * jitterMax * load;
}
static double ExtraCpuProcessingDelayMs(double trafficMbps, double capPerVnfMbps, uint32_t inst, double maxMs) {
  if (inst == 0 || capPerVnfMbps <= 0) return 0.0;
  double load = trafficMbps / (inst * capPerVnfMbps);
  if (load <= 0.6) return 0.2;
  if (load <= 0.8) return 1.0;
  if (load <= 1.0) return 3.0;
  return maxMs;
}

static void DlRxSeqTs(Ptr<const Packet>, const Address&, const Address&, const SeqTsSizeHeader& header) {
  double dMs = (Simulator::Now() - header.GetTs()).GetSeconds() * 1000.0;
  gDlDelaySumMsInt += dMs;
  gDlRxPktsInt++;
  if (gDlHasPrevDelay) gDlJitterSumMsInt += std::abs(dMs - gDlPrevDelayMs);
  gDlPrevDelayMs = dMs;
  gDlHasPrevDelay = true;
}

static void UlRxSeqTs(Ptr<const Packet>, const Address&, const Address&, const SeqTsSizeHeader& header) {
  double dMs = (Simulator::Now() - header.GetTs()).GetSeconds() * 1000.0;
  gUlDelaySumMsInt += dMs;
  gUlRxPktsInt++;
  if (gUlHasPrevDelay) gUlJitterSumMsInt += std::abs(dMs - gUlPrevDelayMs);
  gUlPrevDelayMs = dMs;
  gUlHasPrevDelay = true;
}

static void DlTxTrace(Ptr<const Packet>) { gDlTxPktsInt++; }
static void UlTxTrace(Ptr<const Packet>) { gUlTxPktsInt++; }

std::ofstream csvFile;
static int gAiSockFd = -1;
static struct sockaddr_in gAiServAddr;
static int gLastAction = 1;

static void CollectStats() {
  double now = Simulator::Now().GetSeconds();
  static bool first = true;
  static double lastT = 0.0;
  static uint64_t lastDlRxBytes = 0;
  static uint64_t lastUlRxBytes = 0;

  uint64_t dlRxBytes = gDlSinkApp ? gDlSinkApp->GetTotalRx() : 0;
  uint64_t ulRxBytes = gUlSinkApp ? gUlSinkApp->GetTotalRx() : 0;
  double interval = now - lastT;
  if (interval <= 0.0) interval = 1.0;

  if (first) {
    first = false; lastT = now; lastDlRxBytes = dlRxBytes; lastUlRxBytes = ulRxBytes;
    gDlRxPktsInt = gUlRxPktsInt = gDlTxPktsInt = gUlTxPktsInt = 0;
    gDlDelaySumMsInt = gUlDelaySumMsInt = gDlJitterSumMsInt = gUlJitterSumMsInt = 0.0;
    Simulator::Schedule(Seconds(1.0), &CollectStats);
    return;
  }

  uint64_t dDlBytes = (dlRxBytes >= lastDlRxBytes) ? (dlRxBytes - lastDlRxBytes) : 0;
  uint64_t dUlBytes = (ulRxBytes >= lastUlRxBytes) ? (ulRxBytes - lastUlRxBytes) : 0;
  lastDlRxBytes = dlRxBytes; lastUlRxBytes = ulRxBytes; lastT = now;

  double dlMbps = (dDlBytes * 8.0) / (1e6 * interval);
  double ulMbps = (dUlBytes * 8.0) / (1e6 * interval);
  double totalMbps = dlMbps + ulMbps;

  double appDelayDlMs = (gDlRxPktsInt > 0) ? (gDlDelaySumMsInt / static_cast<double>(gDlRxPktsInt)) : 0.0;
  double appDelayUlMs = (gUlRxPktsInt > 0) ? (gUlDelaySumMsInt / static_cast<double>(gUlRxPktsInt)) : 0.0;
  uint64_t dlJden = (gDlRxPktsInt > 1) ? (gDlRxPktsInt - 1) : 0;
  uint64_t ulJden = (gUlRxPktsInt > 1) ? (gUlRxPktsInt - 1) : 0;
  double appJitterDlMs = (dlJden > 0) ? (gDlJitterSumMsInt / static_cast<double>(dlJden)) : 0.0;
  double appJitterUlMs = (ulJden > 0) ? (gUlJitterSumMsInt / static_cast<double>(ulJden)) : 0.0;

  double lossDlPct = 0.0, lossUlPct = 0.0;
  if (gDlTxPktsInt > 0) {
    int64_t lost = static_cast<int64_t>(gDlTxPktsInt) - static_cast<int64_t>(gDlRxPktsInt);
    lossDlPct = (std::max((int64_t)0, lost) * 100.0) / static_cast<double>(gDlTxPktsInt);
  }
  if (gUlTxPktsInt > 0) {
    int64_t lost = static_cast<int64_t>(gUlTxPktsInt) - static_cast<int64_t>(gUlRxPktsInt);
    lossUlPct = (std::max((int64_t)0, lost) * 100.0) / static_cast<double>(gUlTxPktsInt);
  }

  double fwDlLoad = CpuLoad(dlMbps, gFwCapDl, gFwDlInst);
  double dpiDlLoad = CpuLoad(dlMbps, gDpiCapDl, gDpiDlInst);
  double upfDlLoad = CpuLoad(dlMbps, gUpfCapDl, gUpfDlInst);
  double fwUlLoad = CpuLoad(ulMbps, gFwCapUl, gFwUlInst);
  double dpiUlLoad = CpuLoad(ulMbps, gDpiCapUl, gDpiUlInst);
  double upfUlLoad = CpuLoad(ulMbps, gUpfCapUl, gUpfUlInst);

  double cpuUsageDlPct = 100.0 * std::max({fwDlLoad, dpiDlLoad, upfDlLoad});
  double cpuUsageUlPct = 100.0 * std::max({fwUlLoad, dpiUlLoad, upfUlLoad});

  double cpuMsDl = CpuDelayMsFromLoad(fwDlLoad, gFwBaseMs) + CpuDelayMsFromLoad(dpiDlLoad, gDpiBaseMs) + CpuDelayMsFromLoad(upfDlLoad, gUpfBaseMs);
  double cpuMsUl = CpuDelayMsFromLoad(fwUlLoad, gFwBaseMs) + CpuDelayMsFromLoad(dpiUlLoad, gDpiBaseMs) + CpuDelayMsFromLoad(upfUlLoad, gUpfBaseMs);
  double cpuJitMsDl = CpuJitterMsFromLoad(fwDlLoad, gFwJitterMs) + CpuJitterMsFromLoad(dpiDlLoad, gDpiJitterMs) + CpuJitterMsFromLoad(upfDlLoad, gUpfJitterMs);
  double cpuJitMsUl = CpuJitterMsFromLoad(fwUlLoad, gFwJitterMs) + CpuJitterMsFromLoad(dpiUlLoad, gDpiJitterMs) + CpuJitterMsFromLoad(upfUlLoad, gUpfJitterMs);

  double dlExtraCpuMs = ExtraCpuProcessingDelayMs(dlMbps, gCpuCapMbpsDl, gFwDlInst, gCpuMaxDelayMsDl);
  double ulExtraCpuMs = ExtraCpuProcessingDelayMs(ulMbps, gCpuCapMbpsUl, gFwUlInst, gCpuMaxDelayMsUl);

  double dlCoreLoad = (gFwDlInst > 0) ? (dlMbps / (gFwDlInst * gCpuCapMbpsDl)) : 0.0;
  double ulCoreLoad = (gFwUlInst > 0) ? (ulMbps / (gFwUlInst * gCpuCapMbpsUl)) : 0.0;

  if (dlCoreLoad > gCpuDropThresholdDl) gCpuDropsDl += static_cast<uint64_t>(std::min(1.0, dlCoreLoad - gCpuDropThresholdDl) * (dlMbps * 1e6 / 8.0) * interval / 600.0);
  if (ulCoreLoad > gCpuDropThresholdUl) gCpuDropsUl += static_cast<uint64_t>(std::min(1.0, ulCoreLoad - gCpuDropThresholdUl) * (ulMbps * 1e6 / 8.0) * interval / 600.0);

  double delayDlMs = appDelayDlMs + cpuMsDl + dlExtraCpuMs;
  double delayUlMs = appDelayUlMs + cpuMsUl + ulExtraCpuMs;

  if (gAiSockFd == -1) {
      gAiSockFd = socket(AF_INET, SOCK_DGRAM, 0);
      struct timeval tv; tv.tv_sec = 0; tv.tv_usec = 1000; 
      setsockopt(gAiSockFd, SOL_SOCKET, SO_RCVTIMEO, (const char*)&tv, sizeof tv);
  }

  memset(&gAiServAddr, 0, sizeof(gAiServAddr));
  gAiServAddr.sin_family = AF_INET;
  gAiServAddr.sin_port = htons(9999);
  gAiServAddr.sin_addr.s_addr = inet_addr("127.0.0.1");

  char stateStr[256];
  snprintf(stateStr, sizeof(stateStr), "%.2f,%.2f,%.2f,%.2f,%.2f,%d", cpuUsageDlPct, cpuUsageUlPct, delayDlMs, delayUlMs, totalMbps, gFwDlInst);
  sendto(gAiSockFd, stateStr, strlen(stateStr), 0, (const struct sockaddr *) &gAiServAddr, sizeof(gAiServAddr));

  char actionBuf[32];
  struct sockaddr_in dummyAddr;
  socklen_t len = sizeof(dummyAddr);
  int n = recvfrom(gAiSockFd, actionBuf, sizeof(actionBuf)-1, 0, (struct sockaddr *) &dummyAddr, &len);
  
  if (n > 0) {
      actionBuf[n] = '\0';
      int scaleCmd = atoi(actionBuf);
      gLastAction = scaleCmd;
      if (now - gLastScaleDlS >= gScaleCooldownS) {
          if (scaleCmd == 2 && gFwDlInst < gMaxVnf) { 
              gFwDlInst++; gDpiDlInst++; gUpfDlInst++; gFwUlInst++; gDpiUlInst++; gUpfUlInst++;
              gLastScaleDlS = now;
          } 
          else if (scaleCmd == 0 && gFwDlInst > gMinVnf) { 
              gFwDlInst--; gDpiDlInst--; gUpfDlInst--; gFwUlInst--; gDpiUlInst--; gUpfUlInst--;
              gLastScaleDlS = now;
          }
      }
  }

  double jitterDlMs = appJitterDlMs + cpuJitMsDl;
  double jitterUlMs = appJitterUlMs + cpuJitMsUl;

  gDlRxPktsInt = gUlRxPktsInt = gDlTxPktsInt = gUlTxPktsInt = 0;
  gDlDelaySumMsInt = gUlDelaySumMsInt = gDlJitterSumMsInt = gUlJitterSumMsInt = 0.0;
  
  csvFile << std::fixed << std::setprecision(6)
          << Simulator::Now().GetSeconds() << "," << totalMbps << "," << dlMbps << "," << ulMbps << ","
          << delayDlMs << "," << delayUlMs << "," << jitterDlMs << "," << jitterUlMs << ","
          << lossDlPct << "," << lossUlPct << "," << cpuUsageDlPct << "," << cpuUsageUlPct << ","
          << gCpuDropsDl << "," << gCpuDropsUl << "," << gFwDlInst << "," << gFwUlInst << "," << gLastAction << std::endl;

  Simulator::Schedule(Seconds(1.0), &CollectStats);
}

int main(int argc, char* argv[]) {
  uint16_t numEnb = 1;
  uint16_t numUe  = 1;
  double simTime = 06.0;
  double minDistance = 10.0;
  double maxDistance = 60.0;
  bool harqEnabled = true;
  bool rlcAmEnabled = false;
  
  CommandLine cmd;
  cmd.Parse(argc, argv);
  
  csvFile.open("mmwave.csv");
  csvFile << "time,tp,dl,ul,delay_dl,delay_ul,jitter_dl,jitter_ul,loss_dl,loss_ul,cpu_dl,cpu_ul,cpu_drop_dl,cpu_drop_ul,dl_inst,ul_inst,action\n";

  Config::SetDefault("ns3::MmWaveHelper::RlcAmEnabled", BooleanValue(rlcAmEnabled));
  Config::SetDefault("ns3::MmWaveHelper::HarqEnabled", BooleanValue(harqEnabled));
  Config::SetDefault("ns3::MmWaveFlexTtiMacScheduler::HarqEnabled", BooleanValue(harqEnabled));
  
  Ptr<MmWaveHelper> mmwaveHelper = CreateObject<MmWaveHelper>();
  mmwaveHelper->SetSchedulerType("ns3::MmWaveFlexTtiMacScheduler");
  Ptr<MmWavePointToPointEpcHelper> epcHelper = CreateObject<MmWavePointToPointEpcHelper>();
  mmwaveHelper->SetEpcHelper(epcHelper);
  mmwaveHelper->SetHarqEnabled(harqEnabled);

  ConfigStore cfg;
  cfg.ConfigureDefaults();

  Ptr<Node> pgw = epcHelper->GetPgwNode();
  NodeContainer remoteHostContainer; remoteHostContainer.Create(1);
  Ptr<Node> remoteHost = remoteHostContainer.Get(0);
  NodeContainer vnfNodes; vnfNodes.Create(2);
  gFwNode = vnfNodes.Get(0); Ptr<Node> natNode = vnfNodes.Get(1);

  InternetStackHelper internet;
  internet.Install(remoteHostContainer); internet.Install(vnfNodes);

  PointToPointHelper p2p;
  p2p.SetDeviceAttribute("DataRate", StringValue("10Gbps"));
  p2p.SetDeviceAttribute("Mtu", UintegerValue(1500));
  p2p.SetChannelAttribute("Delay", StringValue("2ms"));
  // Increase buffer to handle office download bursts
  p2p.SetQueue("ns3::DropTailQueue", "MaxSize", StringValue("10000p"));

  NetDeviceContainer devPgwFw = p2p.Install(pgw, gFwNode);
  NetDeviceContainer devFwNat = p2p.Install(gFwNode, natNode);
  NetDeviceContainer devNatRh = p2p.Install(natNode, remoteHost);

  Ipv4AddressHelper ipv4;
  ipv4.SetBase("10.0.1.0", "255.255.255.0"); gIfPgwFw = ipv4.Assign(devPgwFw);
  ipv4.SetBase("10.0.2.0", "255.255.255.0"); gIfFwNat = ipv4.Assign(devFwNat);
  ipv4.SetBase("10.0.3.0", "255.255.255.0"); gIfNatRh = ipv4.Assign(devNatRh);
  gRemoteHostAddr = gIfNatRh.GetAddress(1);

  EnableIpForwarding(pgw); EnableIpForwarding(gFwNode); EnableIpForwarding(natNode);

  Ptr<Ipv4> ipv4Pgw = pgw->GetObject<Ipv4>(); Ptr<Ipv4> ipv4Fw = gFwNode->GetObject<Ipv4>();
  Ptr<Ipv4> ipv4Nat = natNode->GetObject<Ipv4>(); Ptr<Ipv4> ipv4Rh = remoteHost->GetObject<Ipv4>();

  const uint32_t ifPgwToFw = ipv4Pgw->GetInterfaceForDevice(devPgwFw.Get(0));
  const uint32_t ifFwToPgw = ipv4Fw->GetInterfaceForDevice(devPgwFw.Get(1));
  const uint32_t ifFwToNat = ipv4Fw->GetInterfaceForDevice(devFwNat.Get(0));
  const uint32_t ifNatToFw = ipv4Nat->GetInterfaceForDevice(devFwNat.Get(1));
  const uint32_t ifRhToNat = ipv4Rh->GetInterfaceForDevice(devNatRh.Get(1));

  AddStaticRoute(pgw, Ipv4Address("10.0.2.0"), Ipv4Mask("255.255.255.0"), gIfPgwFw.GetAddress(1), ifPgwToFw);
  AddStaticRoute(pgw, Ipv4Address("10.0.3.0"), Ipv4Mask("255.255.255.0"), gIfPgwFw.GetAddress(1), ifPgwToFw);
  AddStaticRoute(gFwNode, Ipv4Address("10.0.3.0"), Ipv4Mask("255.255.255.0"), gIfFwNat.GetAddress(1), ifFwToNat);
  AddStaticRoute(gFwNode, Ipv4Address("7.0.0.0"),  Ipv4Mask("255.0.0.0"),    gIfPgwFw.GetAddress(0), ifFwToPgw);
  AddStaticRoute(natNode, Ipv4Address("7.0.0.0"),   Ipv4Mask("255.0.0.0"),    gIfFwNat.GetAddress(0), ifNatToFw);
  AddStaticRoute(natNode, Ipv4Address("10.0.1.0"),  Ipv4Mask("255.255.255.0"),gIfFwNat.GetAddress(0), ifNatToFw);
  AddStaticRoute(remoteHost, Ipv4Address("7.0.0.0"),Ipv4Mask("255.0.0.0"),    gIfNatRh.GetAddress(0), ifRhToNat);

  SetDefaultRoute(gFwNode, gIfFwNat.GetAddress(1), ifFwToNat);
  SetDefaultRoute(natNode, gIfNatRh.GetAddress(1), ipv4Nat->GetInterfaceForDevice(devNatRh.Get(0)));
  SetDefaultRoute(remoteHost, gIfNatRh.GetAddress(0), ifRhToNat);

  MobilityHelper coreMob; coreMob.SetMobilityModel("ns3::ConstantPositionMobilityModel");
  NodeContainer coreNodes; coreNodes.Add(pgw); coreNodes.Add(gFwNode); coreNodes.Add(natNode); coreNodes.Add(remoteHost);
  coreMob.Install(coreNodes);

  NodeContainer enbNodes; NodeContainer ueNodes;
  enbNodes.Create(numEnb); ueNodes.Create(numUe);

  Ptr<ListPositionAllocator> enbPos = CreateObject<ListPositionAllocator>(); enbPos->Add(Vector(0.0, 0.0, 0.0));
  MobilityHelper enbMob; enbMob.SetMobilityModel("ns3::ConstantPositionMobilityModel");
  enbMob.SetPositionAllocator(enbPos); enbMob.Install(enbNodes);

  Ptr<ListPositionAllocator> uePos = CreateObject<ListPositionAllocator>();
  Ptr<UniformRandomVariable> distRv = CreateObject<UniformRandomVariable>();
  for (uint32_t u = 0; u < ueNodes.GetN(); ++u) uePos->Add(Vector(distRv->GetValue(minDistance, maxDistance), 0.0, 0.0));
  MobilityHelper ueMob; ueMob.SetMobilityModel("ns3::ConstantPositionMobilityModel");
  ueMob.SetPositionAllocator(uePos); ueMob.Install(ueNodes);

  NetDeviceContainer enbDevs = mmwaveHelper->InstallEnbDevice(enbNodes);
  NetDeviceContainer ueDevs  = mmwaveHelper->InstallUeDevice(ueNodes);
  internet.Install(ueNodes);
  Ipv4InterfaceContainer ueIf = epcHelper->AssignUeIpv4Address(NetDeviceContainer(ueDevs));

  Ipv4StaticRoutingHelper sr;
  for (uint32_t u = 0; u < ueNodes.GetN(); ++u) {
    Ptr<Ipv4StaticRouting> ueRt = sr.GetStaticRouting(ueNodes.Get(u)->GetObject<Ipv4>());
    ueRt->SetDefaultRoute(epcHelper->GetUeDefaultGatewayAddress(), 1);
  }

  mmwaveHelper->AttachToClosestEnb(ueDevs, enbDevs);
  gUeAddr = ueIf.GetAddress(0);

  ApplicationContainer serverApps; ApplicationContainer clientApps;

  PacketSinkHelper dlSink("ns3::UdpSocketFactory", InetSocketAddress(Ipv4Address::GetAny(), gDlPort));
  dlSink.SetAttribute("EnableSeqTsSizeHeader", BooleanValue(true));
  ApplicationContainer dlSinkApps = dlSink.Install(ueNodes.Get(0)); serverApps.Add(dlSinkApps);
  gDlSinkApp = DynamicCast<PacketSink>(dlSinkApps.Get(0)); gDlSinkApp->TraceConnectWithoutContext("RxWithSeqTsSize", MakeCallback(&DlRxSeqTs));

  PacketSinkHelper ulSink("ns3::UdpSocketFactory", InetSocketAddress(Ipv4Address::GetAny(), gUlPort));
  ulSink.SetAttribute("EnableSeqTsSizeHeader", BooleanValue(true));
  ApplicationContainer ulSinkApps = ulSink.Install(remoteHost); serverApps.Add(ulSinkApps);
  gUlSinkApp = DynamicCast<PacketSink>(ulSinkApps.Get(0)); gUlSinkApp->TraceConnectWithoutContext("RxWithSeqTsSize", MakeCallback(&UlRxSeqTs));

  DataRate mmwaveRate("1Gbps");
  OnOffHelper dlOnOff("ns3::UdpSocketFactory", InetSocketAddress(gUeAddr, gDlPort));
  dlOnOff.SetAttribute("OnTime", StringValue("ns3::ConstantRandomVariable[Constant=1000000]"));
  dlOnOff.SetAttribute("OffTime", StringValue("ns3::ConstantRandomVariable[Constant=0]"));
  dlOnOff.SetAttribute("PacketSize", UintegerValue(gAppPktSize));
  dlOnOff.SetAttribute("DataRate", DataRateValue(mmwaveRate));
  dlOnOff.SetAttribute("EnableSeqTsSizeHeader", BooleanValue(true));
  ApplicationContainer dlApps = dlOnOff.Install(remoteHost); clientApps.Add(dlApps);
  Ptr<OnOffApplication> dlApp = DynamicCast<OnOffApplication>(dlApps.Get(0));
  if (dlApp) dlApp->TraceConnectWithoutContext("Tx", MakeCallback(&DlTxTrace));

  OnOffHelper ulOnOff("ns3::UdpSocketFactory", InetSocketAddress(gRemoteHostAddr, gUlPort));
  ulOnOff.SetAttribute("OnTime", StringValue("ns3::ConstantRandomVariable[Constant=1000000]"));
  ulOnOff.SetAttribute("OffTime", StringValue("ns3::ConstantRandomVariable[Constant=0]"));
  ulOnOff.SetAttribute("PacketSize", UintegerValue(gAppPktSize));
  ulOnOff.SetAttribute("DataRate", DataRateValue(mmwaveRate));
  ulOnOff.SetAttribute("EnableSeqTsSizeHeader", BooleanValue(true));
  ApplicationContainer ulApps = ulOnOff.Install(ueNodes.Get(0)); clientApps.Add(ulApps);
  Ptr<OnOffApplication> ulAppObj = DynamicCast<OnOffApplication>(ulApps.Get(0));
  if (ulAppObj) ulAppObj->TraceConnectWithoutContext("Tx", MakeCallback(&UlTxTrace));

  serverApps.Start(Seconds(0.1)); clientApps.Start(Seconds(0.1));

  // ==========================================
  // DYNAMIC RANDOMIZED TRAFFIC GENERATOR
  // Optimized for 100-episode ML convergence 
  // Simulating random office video calls & package downloads
  // ==========================================
  Ptr<UniformRandomVariable> loadRv = CreateObject<UniformRandomVariable>();
  // Capping at 0.9 Gbps (900 Mbps) to prevent buffer collapse, 
  // while providing enough load to trigger AI scaling decisions.
  loadRv->SetAttribute("Min", DoubleValue(0.3)); // ~300 Mbps (e.g., background package downloads)
  loadRv->SetAttribute("Max", DoubleValue(0.9)); // ~900 Mbps (e.g., concurrent heavy video calls)

  Ptr<UniformRandomVariable> timeRv = CreateObject<UniformRandomVariable>();
  timeRv->SetAttribute("Min", DoubleValue(1.0)); // Spikes can start anywhere after 1s
  timeRv->SetAttribute("Max", DoubleValue(4.5)); // Spikes must start before 4.5s

  // Baseline light office load
  Simulator::Schedule(Seconds(0.0), [](){
      Config::Set("/NodeList/*/ApplicationList/*/$ns3::OnOffApplication/DataRate", 
                  DataRateValue(DataRate("50Mbps")));
  });

  // Generate 3 totally unpredictable traffic spikes per episode
  for (int i = 0; i < 3; ++i) {
      double tStart = timeRv->GetValue();
      double tEnd = tStart + 0.8; // Each burst lasts 800ms
      
      double gbps = loadRv->GetValue();
      uint64_t bps = static_cast<uint64_t>(gbps * 1000000000.0);

      // Turn random spike ON
      Simulator::Schedule(Seconds(tStart), [bps](){
          Config::Set("/NodeList/*/ApplicationList/*/$ns3::OnOffApplication/DataRate", 
                      DataRateValue(DataRate(bps)));
      });

      // Turn spike OFF (back to baseline)
      Simulator::Schedule(Seconds(tEnd), [](){
          Config::Set("/NodeList/*/ApplicationList/*/$ns3::OnOffApplication/DataRate", 
                      DataRateValue(DataRate("50Mbps")));
      });
  }
  // ==========================================

  gJitterRv->SetAttribute("Mean", DoubleValue(0.0));
  gJitterRv->SetAttribute("Variance", DoubleValue(1.0));

  Simulator::Schedule(Seconds(1.0), &CollectStats);
  Simulator::Stop(Seconds(simTime));
  Simulator::Run();

  csvFile.close();
  Simulator::Destroy();
  return 0;
}
