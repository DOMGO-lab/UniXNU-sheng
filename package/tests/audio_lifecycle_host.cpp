// SPDX-License-Identifier: BSD-2-Clause-Patent
// Extracted production lifecycle with deterministic DMA, APM and six-amp peers.
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
#include "ShengAudioStream.h"
#include "ShengAdsp.h"
#include "ShengCs35l43.h"
#include "ShengStockAudio.h"
#include "ShengCs35Halo.h"
#include "ShengStockFallbackEq.h"
#include "ShengAudioOob.h"
#include "ShengAudioAbi.h"
static unsigned checks;
#define CHECK(v) do {++checks;if(!(v)){std::fprintf(stderr,"FAIL %d: %s\n",__LINE__,#v);std::exit(1);}} while(0)
#define IOLog(...) ((void)0)
constexpr uint32_t kPort=0x2001,kRate=48000,kChannels=2,kPeriodFrames=480,kPeriodBytes=1920;
constexpr uint32_t kSlots=8,kInFlight=4,kRingFrames=SHENG_AUDIO_RING_FRAMES,kBufferBytes=65536,kRing=16;
constexpr uint32_t kCapBytes=960,kCapSlots=8,kCapOffset=32768;
constexpr uint32_t kAudioOutputMuted=1u<<4;
static volatile uint32_t sheng_audio_mic_active,sheng_audio_muted,sheng_audio_amp_mask=63,sheng_audio_dap_tuning;
static bool soloChange;
static unsigned micEdgeCalls;
static void setMicActive(bool active){
    const uint32_t next=active?1u:0u;
    if(sheng_audio_mic_active!=next){sheng_audio_mic_active=next;++micEdgeCalls;}
}
const uint32_t kMicUp[2]={AR_SG_MIC,AR_SG_CAPTURE},kMicDown[2]={AR_SG_CAPTURE,AR_SG_MIC};
static uint64_t clockMs;
static uint64_t nowMs(){return clockMs;}
static uint64_t framesNow(){return 960;}
static uint64_t mach_absolute_time(){return clockMs*1000000;}
static void nanoseconds_to_absolutetime(uint64_t n,uint64_t *v){*v=n;}
static void cacheClean(const void *,size_t){}
static void syncPlayback(){}
static int64_t gBaseCapture;
static void notePeak(const int16_t *,uint32_t,uint32_t){}
static int32_t native_audio_stats[16],native_mic_capture[8],native_audio_sync[5];
static uint32_t native_audio_amps[6][4];
static unsigned ampCalls,ampDown,statusReads,loads,starts,plays,outputs,mutes,pauses,health,shutdowns;
static int ampFailure,loadFailure,phaseFailure,shutdownFailure;
static bool autoProgress,injectLate,dropDsp,seedUserRing;
static int commandFailure,sendFailure,stockFailure,exchangeFailure,policyFault;
static unsigned stockCalls;
static uint32_t gpioValue;
static bool gpioFailure,busFailure;
static unsigned identityFailure;
static std::vector<std::string> events;
static void IOSleep(uint32_t ms){clockMs+=ms;}
static uint32_t rd32(uintptr_t,uint32_t){return gpioFailure?0:gpioValue;}
static void wr32(uintptr_t,uint32_t,uint32_t v){gpioValue=v;}
static bool setupBus(unsigned){return !busFailure;}
static int haloRead(void *,uint32_t,uint8_t *,uint32_t){return 0;}
static int haloWrite(void *,uint32_t,const uint8_t *,uint32_t){return 0;}
static void haloDelay(void *,uint32_t){}
static ShengAudioControl control;
static uint8_t dma[kBufferBytes];
static int16_t playbackRing[kRingFrames*2],captureRing[kRingFrames];
static struct {
    void *ringLock;
    ShengAdspChannel *channel;
    struct Slot {uint32_t length,gen;uint8_t data[GPR_MAX_PACKET];} *ring;
    uint32_t ringHead,ringCount,wakeSeq,sleepSeq,sleepRequested,sleepAcked,rxOverflow,rxRejected;
    bool wasSleeping;
    uint64_t stopAsked;
    uint32_t token,handle,captureHandle,up,want,serving,toneMs,atten,mode;
    uint32_t statOutStarts,statOutStops,statInStarts,statInStops;
    uint32_t channelGen,lastObservedGen;
    uint64_t sessionEpoch;
    uintptr_t ampReset;
    uint64_t dspAddr;
    uint8_t *bufferVa;
    int16_t *out,*in;
    ShengAudioControl *ctl;
    bool running,statusRead,tone,micReady,capturing,outputFault,inputFault,outputBlocked,inputBlocked;
    bool legacyGraphs,stockGraphs,priming,stockDapEnabled,outputMapUncertain,inputMapUncertain,micHardwareReady,hwMuted;
    uint32_t recoveryAttempts,inputRecoveryAttempts,micGraphMask,dapTuning;
    uint64_t next,done,first,capNext,capDone,capPos,outputProgress,inputProgress,outputRetry,inputRetry,ampProgress;
    uint32_t inFlight,capInFlight;
    uint32_t periodFrames,periodBytes,capBytes,inFlightMax;
    ArStream playback,capture;
    ArOobLease configuration;
    Cs35HaloRuntime ampRuntime[CS35_AMPS];
    ShengFbEqState legacyEq;
} gAudio;
static ShengStockAudio descriptor;
#define native_stock_audio descriptor
struct Record {uint32_t opcode;std::vector<uint8_t> wire;};
static std::vector<Record> commands,sends;
static void handle(const ArAnswer &,uint32_t gen=gAudio.lastObservedGen);
static bool wireMode, exitAtWait, sleepOnMute;
static int wireMap,swapAtCommit;
static uint64_t epoch,waitUntil;
static int32_t native_mic_stats[16],native_audio_passed;
static constexpr uint32_t kKeepMs=5000,kMessage=GPR_MAX_PACKET,kCfgOffset=16384,kCfgBytes=16384;
static constexpr int kMillisecondScale=1,THREAD_UNINT=0,THREAD_AWAKENED=0,THREAD_CONTINUE_NULL=0;
static void dspState(void *,int);
static void IOSimpleLockLock(void *) {
    if(swapAtCommit && --swapAtCommit==0){dspState(nullptr,0);++epoch;dspState(nullptr,1);}
}
static void IOSimpleLockUnlock(void *) {}
static void thread_wakeup(void *) {}
static void clock_interval_to_deadline(uint32_t ms,int,uint64_t *end){*end=clockMs+ms;}
static void assert_wait_deadline(void *,int,uint64_t end){waitUntil=end;}
struct Idle {};
static void thread_block(int){if(exitAtWait && waitUntil > clockMs + 10)throw Idle{};clockMs=waitUntil;}
static void clear_wait(int,int){}
static int current_thread(){return 0;}
uint64_t sheng_adsp_channel_epoch(ShengAdspChannel *) { return epoch; }
namespace wire {
    bool stockCommand(uint32_t,const uint8_t *,uint32_t);
    bool nextServeAnswer(ArAnswer &,uint32_t,uint32_t,uint32_t *);
}
using wire::nextServeAnswer;
static bool submit(uint64_t);
static void stopOutput();
static void stopInput();
static bool command(uint32_t,const uint8_t *,uint32_t);
static bool exchange(uint32_t,const uint8_t *,uint32_t,ArAnswer &,bool * = nullptr,bool * = nullptr);
static bool send(const uint8_t *,uint32_t);
static bool nextAnswer(ArAnswer &,uint32_t,uint32_t *);
static void pumpStockPlayback();
static bool stageStockGraph();
static ArAnswer completion(const ArStream &s,unsigned slot){
    ArAnswer a={};a.kind=s.capture?ArReadDone:ArWriteDone;a.opcode=s.capture?AR_OP_READ_DONE:AR_OP_WRITE_DONE;
    a.src_domain=GPR_DOMAIN_ADSP;a.dst_domain=GPR_DOMAIN_APPS;a.src_port=s.endpoint;a.dst_port=s.port;
    a.token=s.slot[slot].token;a.address=s.base+slot*s.bytes;a.handle=s.handle;a.data_bytes=s.bytes;return a;
}
static void readAmpStatus(){++statusReads;}
static void powerDownAmps(){++ampDown;}
static bool runProgram(unsigned amp,const Cs35Step *,unsigned,Cs35Run &run){
    ++ampCalls;std::memset(&run,0,sizeof run);run.reads[0]=identityFailure==2?0:identityFailure==3?UINT32_MAX:identityFailure?0xdead:0x35a43;run.reads[1]=0xb2;
    return int(amp)!=ampFailure;
}
static void fail(int stage){native_audio_stats[0]=-stage;}
static void capStage(int stage){native_mic_capture[0]=stage;}
extern "C" int cs35_halo_load(const Cs35HaloIo *,const ShengStockAudio *,unsigned amp,Cs35HaloRuntime *r){
    ++loads;r->phase=int(amp)==loadFailure?Cs35HaloPoisoned:Cs35HaloLoaded;
    return r->phase==Cs35HaloLoaded;
}
static int phase(const Cs35HaloIo *io,Cs35HaloRuntime *r,unsigned from,unsigned to,unsigned &count,const char *label){
    unsigned amp=(unsigned)(uintptr_t)io->context;++count;events.push_back(std::string(label)+std::to_string(amp));
    CHECK(r->phase==from);if(int(count)==phaseFailure){r->phase=Cs35HaloPoisoned;return 0;}
    r->phase=to;return 1;
}
extern "C" int cs35_halo_start(const Cs35HaloIo *io,Cs35HaloRuntime *r){
    CHECK(gAudio.priming && gAudio.playback.pending==kInFlight);
    if(seedUserRing) for(auto &v:playbackRing)v=777;
    return phase(io,r,Cs35HaloLoaded,Cs35HaloRunning,starts,"start");
}
extern "C" int cs35_halo_play(const Cs35HaloIo *io,Cs35HaloRuntime *r){
    return phase(io,r,Cs35HaloRunning,Cs35HaloPlaying,plays,"play");
}
extern "C" int cs35_halo_output(const Cs35HaloIo *io,Cs35HaloRuntime *r){
    if(!gAudio.hwMuted && !soloChange){
        CHECK(gAudio.done-gAudio.first>=kInFlight && gAudio.priming);
        CHECK(!(control.state&ShengAudioOutputRunning));
    } else {
        CHECK(gAudio.running && !gAudio.priming);
    }
    if(dropDsp)dspState(nullptr,0);
    return phase(io,r,Cs35HaloPlaying,Cs35HaloAudible,outputs,"output");
}
extern "C" int cs35_halo_mute(const Cs35HaloIo *io,Cs35HaloRuntime *r){
    if (sleepOnMute) {
        sleepOnMute=false;
        gAudio.sleepRequested=1;
        ++gAudio.sleepSeq;
        ++gAudio.wakeSeq;
        thread_wakeup(&gAudio.ringCount);
    }
    CHECK(r->phase==Cs35HaloAudible || r->phase==Cs35HaloPlaying);
    return phase(io,r,r->phase,Cs35HaloPlaying,mutes,"mute");
}
extern "C" int cs35_halo_pause(const Cs35HaloIo *io,Cs35HaloRuntime *r){
    return phase(io,r,Cs35HaloPlaying,Cs35HaloRunning,pauses,"pause");
}
extern "C" int cs35_halo_check(const Cs35HaloIo *io,Cs35HaloRuntime *r){
    return phase(io,r,r->phase,r->phase,health,"check");
}
extern "C" int cs35_halo_shutdown(const Cs35HaloIo *io,Cs35HaloRuntime *r){
    ++shutdowns;const int amp=int((uintptr_t)io->context);events.push_back("shutdown"+std::to_string(amp));
    bool ok=amp!=shutdownFailure && r->phase!=Cs35HaloPoisoned;r->phase=ok?Cs35HaloIdle:Cs35HaloPoisoned;return ok;
}
static const uint8_t *lastStock;
static bool stockCommand(uint32_t opcode,const uint8_t *data,uint32_t bytes){
    if(wireMode)return wire::stockCommand(opcode,data,bytes);
    lastStock=data;
    CHECK(opcode==AR_OP_GRAPH_OPEN || opcode==AR_OP_SET_CFG);return int(++stockCalls)!=stockFailure;
}
static void stockFault(uint32_t, int = -1) {}
static void stage(int value) { native_audio_stats[0]=value; }
static void probeAudioModules() {}
static void micBringUp() { CHECK(false); }
static bool publishService() { return !gAudio.serving && gAudio.handle && !gAudio.running; }
static int32_t native_audio_service[8];
static constexpr int16_t kSine[64]={};
#include "audio-lifecycle-production.inc"
namespace wire {
#define nextAnswer receiveWireAnswer
#define exchange exchangeWire
#include "audio-wire.inc"
#undef nextAnswer
#undef exchange
}
int sheng_adsp_cancel_req_id(ShengAdspChannel *,uint64_t){return 0;}
int sheng_adsp_send_tracked(ShengAdspChannel *,const void *bytes,uint32_t n,uint64_t ep,
                            uint64_t,uint64_t id,uint64_t,ShengAdspTx *ticket) {
    GprPacket p{};
    CHECK(ep==epoch && gpr_decode((const uint8_t *)bytes,n,&p)==GprOk && id==p.token);
    commands.push_back({p.opcode,{}});
    if(p.opcode==AR_OP_MEM_MAP && wireMap==1)return -1;
    sheng_adsp_complete(ticket,SHENG_TX_SUBMITTED);
    if(p.opcode==AR_OP_MEM_MAP && wireMap==2)return 0;
    GprPacket a{};
    a.version=GPR_VERSION;a.header_bytes=GPR_HEADER_BYTES;a.src_domain=GPR_DOMAIN_ADSP;a.dst_domain=GPR_DOMAIN_APPS;
    a.src_port=p.dst_port;a.dst_port=p.src_port;a.token=p.token;a.opcode=GPR_OP_BASIC_RESULT;
    uint32_t payload[6]={p.opcode};
    uint32_t size=8;
    if(p.opcode==AR_OP_MEM_MAP) {
        a.opcode=AR_OP_MEM_MAP_DONE;size=4;payload[0]=ar_oob_word(p.payload+8)==uint32_t(gAudio.dspAddr)?7:9;
    } else if(p.opcode==AR_OP_GET_CFG) {
        a.opcode=AR_OP_GET_CFG_DONE;size=24;payload[0]=0;payload[1]=descriptor.dap_iid;
        payload[2]=0x10904;payload[3]=4;payload[5]=1;
    }
    uint8_t packet[kMessage];
    const auto len=gpr_encode(packet,sizeof packet,&a,(const uint8_t *)payload,size);
    CHECK(len);dspReceive(nullptr,packet,len);
    if(p.opcode==AR_OP_MEM_MAP && wireMap==3)swapAtCommit=2;
    return 0;
}
static bool record(uint32_t n,const uint8_t *b,uint32_t opcode){
    GprPacket p={};CHECK(gpr_decode(b,n,&p)==GprOk && p.opcode==opcode);
    commands.push_back({opcode,std::vector<uint8_t>(b,b+n)});events.push_back("cmd"+std::to_string(opcode));
    if(injectLate && opcode==AR_OP_GRAPH_STOP){ArAnswer late=completion(gAudio.playback,0);size_t before=sends.size();handle(late);CHECK(sends.size()==before);}
    return p.token && int(commands.size())!=commandFailure;
}
static bool command(uint32_t n,const uint8_t *b,uint32_t opcode){
    if(wireMode)return wire::command(n,b,opcode);
    bool ok=record(n,b,opcode);if(ok && opcode==AR_OP_MEM_MAP)gAudio.handle=7;return ok;
}
static bool exchange(uint32_t n,const uint8_t *b,uint32_t opcode,ArAnswer &a,bool *answered,bool *uncertain){
    if(wireMode)return wire::exchangeWire(n,b,opcode,a,answered,uncertain);
    if(uncertain)*uncertain=exchangeFailure==1;
    bool ok=record(n,b,opcode);a={};if(answered)*answered=exchangeFailure!=1;
    if(exchangeFailure){a.status=exchangeFailure==2?5:0;return false;}
    if(!ok)return false;
    if(opcode==AR_OP_MEM_MAP){GprPacket p={};CHECK(gpr_decode(b,n,&p)==GprOk);a.handle=ar_oob_word(p.payload+8)==uint32_t(gAudio.dspAddr)?7:9;return true;}
    CHECK(opcode==AR_OP_GET_CFG);a.kind=ArGetCfg;a.param_count=1;a.payload_bytes=4;a.payload[0]=1;
    a.params[0].module_instance_id=descriptor.dap_iid;a.params[0].param_id=0x10904;a.params[0].payload_bytes=4;
    switch(policyFault){case 1:a.status=5;break;case 2:a.kind=ArBasicResult;break;case 3:a.param_count=0;break;
        case 4:a.params[0].module_instance_id++;break;case 5:a.params[0].param_id++;break;
        case 6:a.params[0].error_code=1;break;case 7:a.params[0].payload_bytes=8;break;
        case 8:a.params[0].payload_offset=5;break;case 9:a.payload_bytes=3;break;case 10:a.payload[0]=0;break;case 11:a.params[0].payload_offset=UINT32_MAX;break;case 12:a.param_count=2;break;}
    return true;
}
static bool recordData(const uint8_t *b,uint32_t n){
    GprPacket p={};CHECK(gpr_decode(b,n,&p)==GprOk);sends.push_back({p.opcode,std::vector<uint8_t>(b,b+n)});
    if(p.opcode==AR_OP_WRITE){CHECK(p.dst_port==gAudio.playback.endpoint);
        if(gAudio.priming){static const uint8_t zero[kPeriodBytes]={0};const uint32_t offset=ar_oob_word(p.payload)-uint32_t(gAudio.dspAddr);CHECK(offset+kPeriodBytes<=kCapOffset);CHECK(!std::memcmp(dma+offset,zero,kPeriodBytes));}}
    return p.token && int(sends.size())!=sendFailure;
}
int sheng_adsp_send_epoch(ShengAdspChannel *,const void *b,uint32_t n,uint64_t ep) {
    CHECK(ep && ep==epoch);
    if (!recordData((const uint8_t *)b,n)) return -1;
    GprPacket q{};
    CHECK(gpr_decode((const uint8_t *)b,n,&q)==GprOk);
    if(q.opcode==GPR_OP_APM_GET_SPF_STATE) {
        GprPacket p{};
        p.version=GPR_VERSION;p.header_bytes=GPR_HEADER_BYTES;
        p.src_domain=q.dst_domain;p.dst_domain=q.src_domain;
        p.src_port=q.dst_port;p.dst_port=q.src_port;p.token=q.token;p.opcode=GPR_OP_APM_SPF_STATE;
        uint32_t ready=1;
        uint8_t reply[kMessage];
        const auto size=gpr_encode(reply,sizeof reply,&p,(const uint8_t *)&ready,sizeof ready);
        CHECK(size);
        dspReceive(nullptr,reply,size);
    }
    return 0;
}
static bool send(const uint8_t *b,uint32_t n){
    return wireMode?wire::send(b,n):recordData(b,n);
}
static void sendWriteDone() {
    for (unsigned i=0;i<kSlots;++i) if (gAudio.playback.slot[i].active) {
        const auto a=completion(gAudio.playback,i);
        GprPacket p{};
        p.version=GPR_VERSION;p.header_bytes=GPR_HEADER_BYTES;
        p.src_domain=a.src_domain;p.dst_domain=a.dst_domain;
        p.src_port=a.src_port;p.dst_port=a.dst_port;p.token=a.token;p.opcode=a.opcode;
        uint32_t payload[]={uint32_t(a.address),uint32_t(a.address>>32),a.handle,0};
        uint8_t packet[kMessage];
        const auto n=gpr_encode(packet,sizeof packet,&p,(const uint8_t *)payload,sizeof payload);
        CHECK(n);
        dspReceive(nullptr,packet,n);
        return;
    }
    CHECK(false);
}
static bool nextAnswer(ArAnswer &a,uint32_t ms,uint32_t *gen){
    if(wireMode) {
        if(autoProgress && gAudio.priming && ms==10) sendWriteDone();
        return wire::receiveWireAnswer(a,ms,gen);
    }
    *gen=gAudio.lastObservedGen;
    clockMs+=ms;
    if(autoProgress && gAudio.playback.active)for(unsigned i=0;i<kSlots;++i)if(gAudio.playback.slot[i].active){a=completion(gAudio.playback,i);return true;}
    return false;
}
static void reset(bool stock=false,bool cold=false){
    gAudio={};control={};descriptor={};std::memset(dma,0,sizeof dma);std::memset(playbackRing,0,sizeof playbackRing);std::memset(captureRing,0,sizeof captureRing);
    std::memset(native_audio_stats,0,sizeof native_audio_stats);std::memset(native_mic_capture,0,sizeof native_mic_capture);
    static decltype(gAudio)::Slot ring[kRing];
    wireMode=exitAtWait=false;wireMap=swapAtCommit=0;epoch=1;gAudio.ring=ring;
    dspState(nullptr,1);if(!cold) CHECK(bindAudioSession());
    native_audio_stats[6]=63;gAudio.handle=7;gAudio.captureHandle=9;gAudio.dspAddr=0x1d0000000ULL;
    gAudio.bufferVa=dma;gAudio.out=playbackRing;gAudio.in=captureRing;gAudio.ctl=&control;gAudio.micReady=true;gAudio.micHardwareReady=true;gAudio.micGraphMask=3;
    gAudio.ampReset=1;gAudio.serving=1;clockMs=100;commands.clear();sends.clear();events.clear();
    gAudio.periodFrames=kPeriodFrames;gAudio.periodBytes=kPeriodBytes;gAudio.capBytes=kCapBytes;gAudio.inFlightMax=kInFlight;
    ampCalls=ampDown=statusReads=loads=starts=plays=outputs=mutes=pauses=health=shutdowns=stockCalls=0;
    ampFailure=loadFailure=phaseFailure=shutdownFailure=commandFailure=sendFailure=stockFailure=-1;exchangeFailure=policyFault=0;
    autoProgress=injectLate=dropDsp=seedUserRing=gpioFailure=busFailure=identityFailure=false;gpioValue=2;
    for(unsigned amp=0;amp<6;++amp){native_audio_amps[amp][0]=0x35a43;native_audio_amps[amp][1]=0xb2;}
    if(stock){static const uint32_t sg[]={0xb0000002,0xb0000008,0xb000001c,0xb0000001};
        descriptor.available=1;descriptor.subgraphs=sg;descriptor.subgraph_count=4;
        descriptor.write_iid=0x4001;descriptor.decoder_iid=0x4003;descriptor.converter_iid=0x4004;descriptor.dap_iid=0x4615;
        const unsigned rx[]={0,2,2,3,3,1},tx[]={0,1,0,3,0,2},mask[]={0,1,1,1,0,1};
        for(unsigned amp=0;amp<6;++amp){auto &s=descriptor.amps[amp];s.rx1=rx[amp];s.rx2=rx[amp]+4;s.gain=18;s.noise_gate=16245;
            s.tx_mask=mask[amp];s.tx_sources[0]=mask[amp]?0x36:0;for(auto &v:s.tx_slots)v=tx[amp];}}
    control.state=ShengAudioOutputReady|ShengAudioInputReady;
}
static void stage(){CHECK(stageStockGraph());CHECK(gAudio.stockGraphs && gAudio.stockDapEnabled && loads==6 && !starts && !outputs);}
static void start(){autoProgress=true;startOutput();CHECK(gAudio.running && !gAudio.priming && outputs==6 && gAudio.first==gAudio.done && !control.out_frames);}
static void idleTurn() {
    exitAtWait=true;
    try { serve(0); CHECK(false); } catch (const Idle &) {}
    exitAtWait=false;
}
static void wireStartup(bool stock,bool cold=false) {
    reset(stock,cold);
    wireMode=true;
    control.state=0;
    gAudio.handle=gAudio.captureHandle=gAudio.serving=gAudio.micGraphMask=0;
    gAudio.micReady=false;
    static const uint32_t cfg[]={1,2,8,0,1,0};
    descriptor.graph=descriptor.calibration=descriptor.enable={(const uint8_t *)cfg,sizeof cfg};
    CHECK(gAudio.channelGen==1);
    if(cold) CHECK(!gAudio.lastObservedGen && !gAudio.sessionEpoch);
    else CHECK(gAudio.lastObservedGen==1 && gAudio.sessionEpoch==1);
}
static void testWireLifecycle() {
    for (bool stock : {false,true}) {
        // Start at the first up callback and execute the audioThread startup
        // sequence, including the optional tone before service publication.
        wireStartup(stock,true);
        gAudio.toneMs=1;
        autoProgress=true;
        startup();
        CHECK(gAudio.serving && gAudio.statOutStarts==1 && gAudio.statOutStops==1);
        CHECK(!gAudio.running && !gAudio.outputBlocked && gAudio.handle==7);

        wireStartup(stock,true);
        startup();
        CHECK(gAudio.serving && gAudio.lastObservedGen==1 && gAudio.sessionEpoch==1);
        CHECK(gAudio.handle==7 && gAudio.stockGraphs==stock && gAudio.legacyGraphs!=stock);
        if (stock) CHECK(mapCaptureBuffer() && gAudio.captureHandle==9);
        const auto count=commands.size();
        idleTurn();
        CHECK((control.state & ShengAudioOutputReady) && commands.size()==count && gAudio.handle==7);
        CHECK(gAudio.stockGraphs==stock && gAudio.legacyGraphs!=stock);
        gAudio.tone=true;
        autoProgress=true;
        startOutput();
        CHECK(gAudio.running && gAudio.playback.pending);
        autoProgress=false;
        serve(1);
        CHECK(gAudio.running && gAudio.handle==7 && gAudio.playback.active);
        CHECK(openMicGraphs());
        gAudio.micReady=true;
        startInput();
        CHECK(gAudio.capturing && gAudio.capture.pending);
        auto stale=completion(gAudio.playback,0);
        const auto oldGen=gAudio.channelGen;
        const auto oldDone=gAudio.done;
        const auto n=sends.size();
        sendWriteDone();
        swapAtCommit=2; // Connection changes between ring copy and completeSlot.
        gAudio.want=ShengAudioOutputRunning|ShengAudioInputRunning;
        idleTurn();
        CHECK(gAudio.channelGen==oldGen+2);
        handle(stale,oldGen);
        CHECK(gAudio.done==oldDone && sends.size()==n);
        idleTurn();
        CHECK(!gAudio.running && !gAudio.capturing && !gAudio.inFlight && !gAudio.capInFlight);
        CHECK(!gAudio.playback.pending && !gAudio.capture.pending && !gAudio.micReady);
        CHECK(!gAudio.handle && !gAudio.captureHandle && !gAudio.micGraphMask);
        CHECK(!gAudio.stockGraphs && !gAudio.legacyGraphs && gAudio.sessionEpoch==2);
        CHECK(gAudio.outputMapUncertain && gAudio.inputMapUncertain && !(control.state & 15));

        wireStartup(stock,true);
        startup();
        dspState(nullptr,0);
        ++epoch;
        dspState(nullptr,1);
        idleTurn(); // Idle mappings have no outstanding DMA.
        CHECK(gAudio.sessionEpoch==2 && gAudio.handle && gAudio.micReady);
        CHECK((control.state & (ShengAudioOutputReady|ShengAudioInputReady))==
              (ShengAudioOutputReady|ShengAudioInputReady));
    }
    wireStartup(true);
    CHECK(stageStockGraph());
    publishAudioReady();
    start();
    autoProgress=false;
    control.state|=kAudioOutputMuted;
    sleepOnMute=true; // syncOutputMute runs after the sleepRequested check in serve.
    idleTurn();
    CHECK(!sleepOnMute && gAudio.sleepAcked==1 && !gAudio.running);

    wireStartup(true);
    wireMap=1;
    CHECK(!stageStockGraph() && !gAudio.outputMapUncertain);
    wireMap=0;
    CHECK(recoverStockOutput() && gAudio.handle==7);
    wireStartup(true);
    wireMap=2;
    CHECK(!stageStockGraph() && gAudio.outputMapUncertain && !recoverStockOutput());
    wireStartup(true);
    wireMap=3;
    CHECK(!stageStockGraph() && !gAudio.handle && gAudio.channelGen==3);
    wireStartup(true);
    wireMap=1;
    CHECK(!mapCaptureBuffer() && !gAudio.inputMapUncertain);
    wireMap=0;
    CHECK(recoverStockInput() && gAudio.captureHandle==9);
}
int main(){
    testWireLifecycle();
    reset();
    native_audio_sync[3]=INT32_MAX;
    gAudio.capDone=settlePeriods()+1;
    gAudio.capPos=5000;
    gBaseCapture=0;
    syncCapture();
    CHECK(native_audio_sync[3]==0x7fff0000 && control.cap_resyncs==1);
    native_audio_sync[3]=0;
    // Accepted legacy route and DMA fencing remain unchanged without stock inputs.
    reset();startOutput();CHECK(gAudio.running && gAudio.inFlight==4 && gAudio.playback.pending==4);
    CHECK(ampCalls==6 && commands.size()==4 && sends.size()==4 && control.state&ShengAudioOutputRunning);
    ArAnswer a=completion(gAudio.playback,1),stale=a;handle(a);CHECK(gAudio.done==gAudio.first+1 && sends.size()==5);
    handle(stale);CHECK(sends.size()==5);a=completion(gAudio.playback,2);a.handle++;handle(a);CHECK(sends.size()==5);
    a=completion(gAudio.playback,2);a.status=6;handle(a);CHECK(gAudio.outputFault);injectLate=true;stopOutput();CHECK(!gAudio.running && !gAudio.playback.pending && ampDown==1);
    for(int step=1;step<=4;++step){reset();commandFailure=step;startOutput();CHECK(!gAudio.running && !gAudio.playback.active && ampDown==1);}
    reset();sendFailure=3;startOutput();CHECK(!gAudio.running && !gAudio.playback.pending);
    reset();startOutput();commandFailure=int(commands.size())+1;stopOutput();CHECK(gAudio.outputBlocked && gAudio.playback.poisoned);
    reset();startInput();CHECK(gAudio.capturing && gAudio.capInFlight==4);a=completion(gAudio.capture,0);a.offset=4;a.data_bytes=8;
    for(unsigned i=0;i<4;++i)reinterpret_cast<int16_t*>(dma+kCapOffset+4)[i]=int16_t(20+i);
    uint64_t pos=gAudio.capPos;handle(a);CHECK(gAudio.capPos==pos+4 && captureRing[pos%kRingFrames]==20);
    handle(a);CHECK(gAudio.capPos==pos+4);a=completion(gAudio.capture,1);a.offset=kCapBytes-2;a.data_bytes=4;handle(a);CHECK(gAudio.capPos==pos+4);
    commandFailure=int(commands.size())+1;stopInput();CHECK(gAudio.inputBlocked && !gAudio.micReady && gAudio.capture.poisoned);
    for(int step=1;step<=6;++step){reset();commandFailure=step;CHECK(!openGraphs());CHECK(commands.back().opcode==AR_OP_GRAPH_CLOSE);}
    reset();CHECK(openGraphs() && gAudio.legacyGraphs && !stageStockGraph());
    reset(true);CHECK(setupAmps() && native_audio_stats[6]==63 && ampCalls==6);
    for(int amp=0;amp<6;++amp){reset(true);ampFailure=amp;CHECK(!setupAmps() && native_audio_stats[6]==(63^(1<<amp)));}
    reset();ampFailure=2;CHECK(setupAmps() && native_audio_stats[6]==59);
    for(unsigned bad=2;bad<=3;++bad){reset(true);identityFailure=bad;CHECK(!setupAmps() && !native_audio_stats[6]);}
    // Stock is boot-selectable; it cannot fall back to the bypass writer.
    reset(true);startOutput();CHECK(!gAudio.running && !ampCalls);stage();CHECK(!openGraphs());
    seedUserRing=true;start();CHECK(starts==6 && plays==6 && !statusReads && gAudio.playback.endpoint==0x4001);
    CHECK(playbackRing[0]==777 && playbackRing[kRingFrames*2-1]==777);CHECK(checkStockAmps() && health==6);
    autoProgress=false;events.clear();injectLate=true;stopOutput();CHECK(!gAudio.running && !gAudio.outputBlocked && mutes==6 && pauses==6 && !ampDown);
    for(unsigned i=0;i<6;++i)CHECK(events[i]=="mute"+std::to_string(i));
    clockMs+=1000;autoProgress=true;startOutput();CHECK(gAudio.running && starts==6 && plays==12 && outputs==12);stopOutput();
    // Every amp position and each startup phase fails closed.
    for(int amp=0;amp<6;++amp){
        reset(true);ampFailure=amp;CHECK(!stageStockGraph() && gAudio.outputBlocked && shutdowns==12);
        reset(true);loadFailure=amp;CHECK(!stageStockGraph() && gAudio.outputBlocked && shutdowns==12);
        for(unsigned op=0;op<3;++op){reset(true);stage();phaseFailure=amp+1;autoProgress=true;
            if(op==1)starts=100;if(op==2)starts=plays=100;startOutput();CHECK(!gAudio.running && gAudio.outputBlocked && !(control.state&ShengAudioOutputRunning));}}
    for(int step=1;step<=3;++step){reset(true);stockFailure=step;CHECK(!stageStockGraph() && gAudio.outputBlocked && !gAudio.stockGraphs);}
    for(int step=1;step<=3;++step){reset(true);commandFailure=step;CHECK(!stageStockGraph() && gAudio.outputBlocked);}
    for(int bad=1;bad<=12;++bad){reset(true);policyFault=bad;CHECK(!stageStockGraph() && gAudio.outputBlocked && !gAudio.stockDapEnabled);}
    reset(true);stage();startOutput();CHECK(!gAudio.running && gAudio.outputBlocked && !outputs); // no owned completion
    reset(true);stage();dropDsp=true;startOutput();CHECK(!gAudio.running && !outputs); // no completions is also fail-closed
    reset(true);stage();autoProgress=true;dropDsp=true;startOutput();CHECK(!gAudio.running && gAudio.outputBlocked);
    for(int amp=0;amp<6;++amp){
        reset(true);stage();start();autoProgress=false;phaseFailure=amp+1;stopOutput();CHECK(!gAudio.running && gAudio.outputBlocked);
        reset(true);stage();start();autoProgress=false;mutes=100;phaseFailure=amp+1;stopOutput();CHECK(!gAudio.running && gAudio.outputBlocked);
        reset(true);stage();start();autoProgress=false;phaseFailure=amp+1;CHECK(!checkStockAmps() && gAudio.outputBlocked && shutdowns==6);
    }
    reset(true);stage();startInput();autoProgress=false;gAudio.outputBlocked=true;CHECK(recoverStockOutput());
    CHECK(gAudio.capturing && gAudio.capture.active && gAudio.captureHandle==9);
    // CLOSE and UNMAP ACKs fence recovery; physical reset verifies all identities.
    reset(true);stage();start();autoProgress=false;gAudio.outputFault=true;stopOutput();CHECK(gAudio.outputBlocked);
    const uint32_t captureHandle=gAudio.captureHandle;clockMs+=5000;CHECK(recoverStockOutput());
    CHECK(!gAudio.outputBlocked && gAudio.stockGraphs && gAudio.captureHandle==captureHandle && control.state&ShengAudioOutputReady);
    for(int step=2;step<=3;++step){reset(true);stage();gAudio.outputBlocked=true;commandFailure=int(commands.size())+step;
        CHECK(!recoverStockOutput() && gAudio.outputBlocked && gAudio.handle==7 && gAudio.recoveryAttempts==1);}
    for(int bad=0;bad<3;++bad){reset(true);stage();gAudio.outputBlocked=true;gpioFailure=bad==0;busFailure=bad==1;identityFailure=bad==2;
        CHECK(!recoverStockOutput() && gAudio.outputBlocked && !gAudio.handle);}
    reset(true);gAudio.outputMapUncertain=true;CHECK(!recoverStockOutput() && !gAudio.recoveryAttempts);
    reset(true);gAudio.handle=0;exchangeFailure=1;CHECK(!stageStockGraph() && gAudio.outputMapUncertain);CHECK(!recoverStockOutput());
    reset(true);gAudio.handle=0;exchangeFailure=2;CHECK(!stageStockGraph() && !gAudio.outputMapUncertain);exchangeFailure=0;CHECK(recoverStockOutput());
    reset(true);stage();gAudio.outputBlocked=true;for(int n=0;n<3;++n){commandFailure=int(commands.size())+2;CHECK(!recoverStockOutput());clockMs+=5000;}
    size_t count=commands.size();CHECK(!recoverStockOutput() && commands.size()==count);
    reset(true);stage();dspState(nullptr,0);observeStockDspState();
    CHECK(gAudio.outputBlocked && gAudio.inputBlocked && !gAudio.stockDapEnabled && !gAudio.micReady);
    CHECK(!(control.state&(ShengAudioOutputReady|ShengAudioInputReady)));
    reset();dspState(nullptr,0);observeStockDspState();CHECK(gAudio.outputBlocked && gAudio.inputBlocked);
    // Capture has its own map and recovery does not touch output graph, amps or map.
    reset(true);gAudio.captureHandle=0;CHECK(mapCaptureBuffer() && gAudio.captureHandle && gAudio.handle==7);
    reset(true);gAudio.captureHandle=0;exchangeFailure=1;CHECK(!mapCaptureBuffer() && gAudio.inputMapUncertain);CHECK(!recoverStockInput());
    reset(true);stage();startInput();CHECK(gAudio.capture.handle==9);gAudio.inputFault=true;stopInput();CHECK(gAudio.inputBlocked);
    clockMs+=5000;unsigned beforeLoads=loads;CHECK(recoverStockInput());CHECK(gAudio.handle==7 && gAudio.micReady && !gAudio.inputBlocked && loads==beforeLoads);
    for(int step=1;step<=5;++step){reset(true);gAudio.inputBlocked=true;commandFailure=step;CHECK(!recoverStockInput() && gAudio.inputBlocked && gAudio.captureHandle==9);}
    reset(true);gAudio.inputBlocked=true;gAudio.inputRecoveryAttempts=3;CHECK(!recoverStockInput() && commands.empty());
    for(int step=1;step<=8;++step){reset();commandFailure=step;CHECK(!openMicGraphs() && !gAudio.micReady);CHECK(commands.back().opcode==AR_OP_GRAPH_CLOSE);}
    reset();CHECK(openMicGraphs() && commands.size()==8 && gAudio.micGraphMask==3);CHECK(closeMicGraphs(true,true,true) && !gAudio.micGraphMask);
    reset();gAudio.token=UINT32_MAX-1;CHECK(nextToken()==UINT32_MAX);CHECK(!nextToken() && gAudio.token==UINT32_MAX);
    // Hardware mute/unmute on stock route: CS35L43 mutes & unmutes cleanly without dropping stream, and starting muted skips outputStockAmps.
    reset(true);stage();start();autoProgress=false;CHECK(gAudio.running && !gAudio.hwMuted && outputs==6);
    control.state|=kAudioOutputMuted;syncOutputMute();
    CHECK(sheng_audio_muted==1 && gAudio.hwMuted && mutes==6 && gAudio.running);
    for(unsigned i=0;i<6;++i)CHECK(gAudio.ampRuntime[i].phase==Cs35HaloPlaying);
    CHECK(checkStockAmps()); // health check succeeds while hardware-muted in Cs35HaloPlaying
    control.state&=~kAudioOutputMuted;syncOutputMute();
    CHECK(sheng_audio_muted==0 && !gAudio.hwMuted && outputs==12);
    for(unsigned i=0;i<6;++i)CHECK(gAudio.ampRuntime[i].phase==Cs35HaloAudible);
    stopOutput();CHECK(!gAudio.running && !gAudio.hwMuted && mutes==12 && pauses==6);
    // Start while already muted: skips outputStockAmps(), keeps amps in Cs35HaloPlaying until unmuted.
    clockMs+=1000;autoProgress=true;control.state|=kAudioOutputMuted;startOutput();
    CHECK(gAudio.running && gAudio.hwMuted && outputs==12);
    for(unsigned i=0;i<6;++i)CHECK(gAudio.ampRuntime[i].phase==Cs35HaloPlaying);
    autoProgress=false;stopOutput();CHECK(!gAudio.running && !gAudio.hwMuted && pauses==12);
    // The amplifier mask mutes and restores single amplifiers of a running stock route; the default leaves the route alone.
    reset(true);stage();start();autoProgress=false;soloChange=true;
    unsigned soloMutes=mutes,soloOutputs=outputs;
    syncAmpSolo();CHECK(mutes==soloMutes && outputs==soloOutputs);
    sheng_audio_amp_mask=10;syncAmpSolo(); // the two tweeters, amplifiers 1 and 3
    CHECK(mutes==soloMutes+4 && outputs==soloOutputs && gAudio.running && !gAudio.outputFault);
    for(unsigned i=0;i<6;++i)CHECK(gAudio.ampRuntime[i].phase==((10u>>i&1)?Cs35HaloAudible:Cs35HaloPlaying));
    CHECK(checkStockAmps());syncAmpSolo();CHECK(mutes==soloMutes+4 && outputs==soloOutputs);
    sheng_audio_amp_mask=53;syncAmpSolo();CHECK(mutes==soloMutes+6 && outputs==soloOutputs+4);
    for(unsigned i=0;i<6;++i)CHECK(gAudio.ampRuntime[i].phase==((53u>>i&1)?Cs35HaloAudible:Cs35HaloPlaying));
    sheng_audio_amp_mask=63;syncAmpSolo();CHECK(mutes==soloMutes+6 && outputs==soloOutputs+6);
    for(unsigned i=0;i<6;++i)CHECK(gAudio.ampRuntime[i].phase==Cs35HaloAudible);
    // A hardware mute owns every amplifier until it ends, and a stopped route is not touched.
    control.state|=kAudioOutputMuted;syncOutputMute();soloMutes=mutes;soloOutputs=outputs;
    sheng_audio_amp_mask=10;syncAmpSolo();CHECK(mutes==soloMutes && outputs==soloOutputs);
    control.state&=~kAudioOutputMuted;syncOutputMute();syncAmpSolo();
    for(unsigned i=0;i<6;++i)CHECK(gAudio.ampRuntime[i].phase==((10u>>i&1)?Cs35HaloAudible:Cs35HaloPlaying));
    stopOutput();soloMutes=mutes;soloOutputs=outputs;syncAmpSolo();CHECK(mutes==soloMutes && outputs==soloOutputs && !gAudio.running);
    // A failed step blocks the route like any other amplifier failure.
    reset(true);stage();sheng_audio_amp_mask=63;soloChange=false;start();autoProgress=false;soloChange=true;
    sheng_audio_amp_mask=10;phaseFailure=int(mutes)+1;syncAmpSolo();
    CHECK(gAudio.outputFault && gAudio.outputBlocked && shutdowns>=6);phaseFailure=-1;
    sheng_audio_amp_mask=63;soloChange=false;
    // A tuning set is sent once per change, while playing, and a refused one leaves the running set and the route alone.
    reset(true);
    static const uint8_t setData[3]={1,2,3};
    static const ArStockBytes sets[3]={{&setData[0],1},{&setData[1],1},{&setData[2],1}};
    sheng_audio_dap_tuning=1;stage();unsigned calls=stockCalls;syncDapTuning();CHECK(stockCalls==calls && !sheng_audio_dap_tuning); // none built in
    descriptor.tunings=sets;descriptor.tuning_count=3;
    start();autoProgress=false;syncDapTuning();CHECK(stockCalls==calls && !gAudio.dapTuning);
    sheng_audio_dap_tuning=1;syncDapTuning();CHECK(stockCalls==calls+1 && gAudio.dapTuning==1 && lastStock==&setData[1] && gAudio.running);
    syncDapTuning();CHECK(stockCalls==calls+1);
    sheng_audio_dap_tuning=2;syncDapTuning();CHECK(stockCalls==calls+2 && gAudio.dapTuning==2 && lastStock==&setData[2]);
    sheng_audio_dap_tuning=0;syncDapTuning();CHECK(stockCalls==calls+3 && !gAudio.dapTuning && lastStock==&setData[0]);
    sheng_audio_dap_tuning=7;syncDapTuning();CHECK(stockCalls==calls+3 && !sheng_audio_dap_tuning);
    sheng_audio_dap_tuning=1;stockFailure=int(stockCalls)+1;syncDapTuning();stockFailure=-1;
    CHECK(!gAudio.dapTuning && !sheng_audio_dap_tuning && gAudio.running && !gAudio.outputFault && !gAudio.outputBlocked);
    // A graph opened again starts with the stock set, so the selected one is sent again.
    sheng_audio_dap_tuning=1;syncDapTuning();CHECK(gAudio.dapTuning==1);
    gAudio.outputBlocked=true;stopOutput();clockMs+=5000;CHECK(recoverStockOutput() && !gAudio.dapTuning);
    calls=stockCalls;syncDapTuning();CHECK(stockCalls==calls+1 && gAudio.dapTuning==1 && lastStock==&setData[1]);
    descriptor.tunings=nullptr;descriptor.tuning_count=0;sheng_audio_dap_tuning=0;
    // Legacy mute/unmute powers down / powers up CS35L43 amps.
    reset(false);native_audio_stats[6]=63;startOutput();CHECK(gAudio.running && !gAudio.hwMuted);
    const unsigned downBefore=ampDown,upBefore=ampCalls;
    control.state|=kAudioOutputMuted;syncOutputMute();CHECK(gAudio.hwMuted && ampDown==downBefore+1);
    control.state&=~kAudioOutputMuted;syncOutputMute();CHECK(!gAudio.hwMuted && ampCalls==upBefore+6);
    stopOutput();
    // Mic active edge notifications fire on startInput success and stopInput.
    reset(true);stage();sheng_audio_mic_active=0;micEdgeCalls=0;
    startInput();CHECK(gAudio.capturing && sheng_audio_mic_active==1 && micEdgeCalls==1);
    stopInput();CHECK(!gAudio.capturing && sheng_audio_mic_active==0 && micEdgeCalls==2);
    std::printf("PASS audio lifecycle: %u checks\n",checks);
}
