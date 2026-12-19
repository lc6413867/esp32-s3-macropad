/* ESP32-S3 SuperMini MacroPad
 * Target: ESP32 core 3.3.12, HijelHID_BLEKeyboard 0.6.0, NimBLE 2.5.2.
 * Web configuration firmware v2.2; serial interaction trace enabled by default.
 */
#include <Arduino.h>
#include <Preferences.h>
#include <atomic>
#include <USB.h>
#include <USBHID.h>
#include <tusb.h>
#if ARDUINO_USB_MODE != 0
#error Select USB Mode: USB-OTG (TinyUSB)
#endif
// Raw HID usages match the existing BLE mappings; no ASCII translation.
static const uint8_t usbDescriptor[]={
 TUD_HID_REPORT_DESC_KEYBOARD(HID_REPORT_ID(1)),
 HID_USAGE_PAGE(HID_USAGE_PAGE_CONSUMER), HID_USAGE(HID_USAGE_CONSUMER_CONTROL),
 HID_COLLECTION(HID_COLLECTION_APPLICATION), HID_REPORT_ID(4)
 HID_LOGICAL_MIN(0), HID_LOGICAL_MAX_N(0xFFFF,2),
 HID_USAGE_MIN(0), HID_USAGE_MAX_N(0xFFFF,2),
 HID_REPORT_COUNT(1), HID_REPORT_SIZE(16),
 HID_INPUT(HID_DATA | HID_ARRAY | HID_ABSOLUTE), HID_COLLECTION_END
};
class MacroUSB: public USBHIDDevice {
public:
 USBHID hid;
 MacroUSB() { USBHID::addDevice(this,sizeof(usbDescriptor)); }
 uint16_t _onGetDescriptor(uint8_t* dst) override {
   memcpy(dst,usbDescriptor,sizeof(usbDescriptor)); return sizeof(usbDescriptor);
 }
 bool key(uint8_t code,uint8_t mods) {
   uint8_t report[8]={mods,0,0,0,0,0,0,0};
   if(code>=0xE0) report[0]|=1<<(code-0xE0); else report[2]=code;
   return hid.SendReport(1,report,sizeof(report),30);
 }
 bool media(uint16_t usage) { return hid.SendReport(4,&usage,2,30); }
 bool release() { bool k=key(0,0); bool m=media(0); return k&&m; }
} usbKeyboard;
// 0=AUTO, 1=USB, 2=BLE. activeOutput is owned by the output worker.
std::atomic<uint8_t> outputMode{0}, activeOutput{0};

#include <WiFi.h>
#include <WebServer.h>
#include <freertos/semphr.h>
#include <HijelHID_BLEKeyboard.h>
#include <atomic>
#include <ctype.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

constexpr uint8_t SLOT_COUNT=12, MAX_STEPS=64, QUEUE_SIZE=12;
constexpr uint16_t MAX_SCRIPT=768, DEBOUNCE_MS=20, LONG_MS=600, DOUBLE_MS=280;
constexpr uint16_t HOLD_MS=35, GAP_MS=35, CONNECT_SETTLE_MS=1500;
constexpr uint8_t PIN_A=7, PIN_B=8;
const char* const slots[SLOT_COUNT]={"K1.S","K1.L","K1.D","K2.S","K2.L","K2.D",
 "K3.S","K3.L","K3.D","ENC.CW","ENC.CCW","ENC.S"};
const char* const defaults[SLOT_COUNT]={
 "M:PLAY_PAUSE","M:STOP","M:MUTE", "M:PREV","M:VOLDOWN","K:CTRL+Z",
 "M:NEXT","M:VOLUP","K:CTRL+Y", "M:VOLUP","M:VOLDOWN","M:MUTE"};
struct Step { uint8_t kind, mods; uint16_t code, ms; }; // K, M, W
struct Macro { uint8_t count; Step steps[MAX_STEPS]; };
struct Job { uint32_t epoch; Macro macro; };
struct Button { uint8_t pin, base; bool raw, stable, held, pending, second; uint32_t changed, down, up; };
struct Named { const char* name; uint16_t value; };
const Named keyNames[]={
 {"ENTER",KEY_RETURN},{"ESC",KEY_ESCAPE},{"TAB",KEY_TAB},{"SPACE",KEY_SPACE},
 {"BACKSPACE",KEY_BACKSPACE},{"DELETE",KEY_DELETE},{"INSERT",KEY_INSERT},
 {"HOME",KEY_HOME},{"END",KEY_END},{"PAGEUP",KEY_PAGE_UP},{"PAGEDOWN",KEY_PAGE_DOWN},
 {"UP",KEY_UP},{"DOWN",KEY_DOWN},{"LEFT",KEY_LEFT},{"RIGHT",KEY_RIGHT},
 {"CAPSLOCK",KEY_CAPS_LOCK},{"PRINTSCREEN",KEY_PRINT_SCREEN},
 {"MINUS",KEY_MINUS},{"EQUAL",KEY_EQUAL},{"COMMA",KEY_COMMA},{"DOT",KEY_DOT},
 {"SLASH",KEY_SLASH},{"BACKSLASH",KEY_BACKSLASH},{"SEMICOLON",KEY_SEMICOLON},
 {"APOSTROPHE",KEY_APOSTROPHE},{"LEFTBRACE",KEY_LEFTBRACE},{"RIGHTBRACE",KEY_RIGHTBRACE},{"GRAVE",KEY_GRAVE}};
const Named mediaNames[]={
 {"PLAY_PAUSE",MEDIA_PLAY_PAUSE},{"PLAY",MEDIA_PLAY},{"PAUSE",MEDIA_PAUSE},
 {"STOP",MEDIA_STOP},{"NEXT",MEDIA_NEXT_TRACK},{"PREV",MEDIA_PREV_TRACK},
 {"MUTE",MEDIA_MUTE},{"VOLUP",MEDIA_VOLUME_UP},{"VOLDOWN",MEDIA_VOLUME_DOWN},
 {"BRIGHTUP",MEDIA_BRIGHTNESS_UP},{"BRIGHTDOWN",MEDIA_BRIGHTNESS_DOWN}};
HijelHID_BLEKeyboard keyboard("S3 MacroPad","DIY",100);
Preferences prefs;
// Local configuration hotspot. Change the password here before uploading if desired.
const char* AP_SSID="S3-MacroPad-Setup";
const char* AP_PASSWORD="MacroPad2026";
WebServer server(80);
SemaphoreHandle_t configMutex=nullptr;
uint32_t revision=0;
std::atomic<bool> webReady{false};
constexpr uint32_t CONFIG_IDLE_MS=5UL*60UL*1000UL;
// These timestamps are owned only by the web task (including its handlers).
uint32_t webLastActivity=0, webExitAt=0;
bool webExitPending=false;
String scripts[SLOT_COUNT];
Macro mappings[SLOT_COUNT];
Button buttons[4]={{4,0},{5,3},{6,6},{9,11}};
QueueHandle_t jobs=nullptr;
std::atomic<uint32_t> epoch{1};
std::atomic<bool> ready{false}, busy{false};
uint32_t dropped=0, ignored=0;
bool storageOK=false, dirty=false, trace=true;
int encoderEdges=4, encoderDirection=1;
portMUX_TYPE encMux=portMUX_INITIALIZER_UNLOCKED;
volatile uint8_t encPrevious=3;
volatile int32_t encDelta=0;
int encRemainder=0;
String tx, rx;
size_t txPos=0;
bool rxOverflow=false;

void say(const String& s) {
  if (!Serial) return;
  if(txPos) { tx.remove(0,txPos); txPos=0; }
  if(tx.length()+s.length()+2<=16384) tx+=s+"\r\n";
}
bool number(const String& s, uint32_t lo, uint32_t hi, uint32_t& out) {
  if(!s.length()) return false;
  int base=10, start=0;
  if(s.startsWith("0X")) { base=16; start=2; }
  if(start==(int)s.length()) return false;
  uint32_t v=0;
  for(unsigned i=start;i<s.length();i++) {
    char c=s[i]; int d=(c>='0'&&c<='9')?c-'0':(c>='A'&&c<='F'?c-'A'+10:-1);
    if(d<0||d>=base||v>(hi-(uint32_t)d)/(uint32_t)base||(uint32_t)d>hi) return false;
    v=v*base+d;
  }
  if(v<lo||v>hi) return false;
  out=v; return true;
}
uint16_t lookup(const String& s,const Named* list,size_t n) {
  for(size_t i=0;i<n;i++) if(s==list[i].name) return list[i].value;
  return 0;
}
uint8_t keycode(const String& s) {
  if(s.length()==1) {
    char c=s[0]; if(c>='A'&&c<='Z') return KEY_A+c-'A';
    if(c>='1'&&c<='9') return KEY_1+c-'1'; if(c=='0') return KEY_0;
  }
  uint32_t v;
  if(s.startsWith("F")&&number(s.substring(1),1,24,v)) return v<=12?KEY_F1+v-1:KEY_F13+v-13;
  if(s.startsWith("0X")&&number(s,4,0xE7,v)) return (uint8_t)v;
  return lookup(s,keyNames,sizeof(keyNames)/sizeof(keyNames[0]));
}
uint8_t modifier(const String& s) {
  if(s=="CTRL"||s=="LCTRL") return 1;
  if(s=="SHIFT"||s=="LSHIFT") return 2;
  if(s=="ALT"||s=="LALT"||s=="OPTION") return 4;
  if(s=="GUI"||s=="WIN"||s=="CMD"||s=="LGUI") return 8;
  if(s=="RCTRL") return 16; if(s=="RSHIFT") return 32;
  if(s=="RALT") return 64; if(s=="RGUI") return 128; return 0;
}
bool parseMacro(String script, Macro& result, String& error) {
  result={}; script.trim(); script.toUpperCase();
  if(script=="NONE") return true;
  if(!script.length()||script.length()>MAX_SCRIPT) { error="empty/too long"; return false; }
  int start=0; uint32_t duration=0;
  while(start<(int)script.length()) {
    int end=script.indexOf(';',start); if(end<0) end=script.length();
    String token=script.substring(start,end); token.trim();
    if(token.length()<3||token[1]!=':'||result.count>=MAX_STEPS) { error="bad step/count"; return false; }
    Step st={}; st.kind=token[0]; String arg=token.substring(2); arg.trim(); uint32_t v;
    if(st.kind=='W') {
      if(!number(arg,0,60000,v)) { error="WAIT range 0..60000"; return false; } st.ms=v; duration+=v;
    } else if(st.kind=='M') {
      st.code=lookup(arg,mediaNames,sizeof(mediaNames)/sizeof(mediaNames[0]));
      if(!st.code&&arg.startsWith("0X")&&number(arg,1,0xFFFF,v)) st.code=v;
      if(!st.code) { error="unknown media"; return false; } duration+=HOLD_MS+GAP_MS;
    } else if(st.kind=='K') {
      int p=0; bool hasKey=false;
      while(p<(int)arg.length()) {
        int q=arg.indexOf('+',p); if(q<0) q=arg.length();
        String part=arg.substring(p,q); part.trim(); uint8_t mod=modifier(part);
        if(mod) st.mods|=mod;
        else { uint8_t code=keycode(part); if(!code||hasKey) { error="one key plus modifiers required"; return false; } st.code=code; hasKey=true; }
        p=q+1;
        if(p==(int)arg.length()) { error="trailing +"; return false; }
      }
      if(!hasKey) {
        if(!st.mods) { error="missing key"; return false; }
        for(uint8_t bit=0;bit<8;bit++) if(st.mods&(1<<bit)) { st.code=0xE0+bit; break; }
      }
      duration+=HOLD_MS+GAP_MS;
    } else { error="use K:/M:/W:"; return false; }
    if(duration>300000) { error="macro exceeds 5 minutes"; return false; }
    result.steps[result.count++]=st; start=end+1;
    if(start==(int)script.length()) { error="trailing semicolon"; return false; }
  }
  return true;
}
int slotId(String s) { s.trim(); s.toUpperCase(); for(int i=0;i<SLOT_COUNT;i++) if(s==slots[i]) return i; return -1; }
void loadDefaults() {
  String e; for(int i=0;i<SLOT_COUNT;i++) { scripts[i]=defaults[i]; parseMacro(scripts[i],mappings[i],e); }
  encoderEdges=4; encoderDirection=1; outputMode=0; dirty=true; revision++;
}
uint32_t hashText(const String& s) { uint32_t h=2166136261u; for(unsigned i=0;i<s.length();i++) { h^=(uint8_t)s[i]; h*=16777619u; } return h; }
String configText() {
  String s="MP3\n"+String(encoderEdges)+"\n"+String(encoderDirection)+"\n";
  for(int i=0;i<SLOT_COUNT;i++) s+=scripts[i]+"\n";
  s+=String(outputMode.load())+"\n";
  return s;
}
bool saveConfig() {
  if(!storageOK) return false;
  String body=configText(); String blob=String(hashText(body))+"\n"+body;
  bool ok=prefs.putString("config",blob)==blob.length(); if(ok) dirty=false; return ok;
}
bool loadConfig() {
  if(!storageOK) return false;
  if(prefs.getStringLength("config")>12000) return false;
  String blob=prefs.getString("config",""); int p=blob.indexOf('\n');
  if(p<1) return false;
  uint32_t h; if(!number(blob.substring(0,p),0,UINT32_MAX,h)) return false;
  String body=blob.substring(p+1); if(hashText(body)!=h) return false;
  // Migrate v1's first 12 mappings; its encoder long/double mappings are removed.
  bool legacy=body.startsWith("MP1\n"); bool current=body.startsWith("MP3\n"); int count=legacy?17:(current?16:15);
  String lines[17]; int start=0;
  for(int i=0;i<count;i++) { int end=body.indexOf('\n',start); if(end<0) return false; lines[i]=body.substring(start,end); start=end+1; }
  if(start!=(int)body.length()||(!legacy&&!current&&lines[0]!="MP2")) return false;
  if(lines[1]!="2"&&lines[1]!="4") return false;
  if(lines[2]!="1"&&lines[2]!="-1") return false;
  if(current&&lines[15]!="0"&&lines[15]!="1"&&lines[15]!="2") return false;
  Macro temp; String error;
  for(int i=0;i<SLOT_COUNT;i++) if(!parseMacro(lines[i+3],temp,error)) return false;
  for(int i=0;i<SLOT_COUNT;i++) { scripts[i]=lines[i+3]; parseMacro(scripts[i],mappings[i],error); }
  encoderEdges=lines[1].toInt(); encoderDirection=lines[2].toInt(); outputMode=current?lines[15].toInt():0; dirty=!current; revision++; return true;
}
void fire(int id) {
  String event=trace?String(millis())+"ms EVENT "+slots[id]+" -> ":"";
  if(!mappings[id].count) { if(trace) say(event+"DISABLED"); return; }
  if(!ready.load()) { ignored++; if(trace) say(event+"OUTPUT_NOT_READY"); return; }
  Job j; j.epoch=epoch.load(); j.macro=mappings[id];
  if(xQueueSend(jobs,&j,0)!=pdTRUE) { dropped++; if(trace) say(event+"QUEUE_FULL"); }
  else if(trace) say(event+"QUEUED "+(activeOutput.load()==1?"USB":"BLE"));
}
void stopMacros() {
  epoch.fetch_add(1); xQueueReset(jobs);
}
const char* modeName(uint8_t mode) { return mode==1?"USB":mode==2?"BLE":"AUTO"; }
uint8_t desiredOutput() {
 uint8_t mode=outputMode.load();
 return mode==0?(tud_mounted()?1:2):mode;
}
bool outputConnected(uint8_t route) {
 return route==1?(tud_mounted()&&!tud_suspended()):keyboard.isPaired();
}
bool releaseOutput(uint8_t route) {
 if(route==1) return usbKeyboard.release();
 if(route==2) keyboard.releaseAll();
 return true;
}
bool waitSafe(uint32_t ms,uint32_t generation) {
 uint32_t start=millis(); uint8_t route=activeOutput.load();
 do {
   if(epoch.load()!=generation||desiredOutput()!=route||!outputConnected(route)) return false;
   if((uint32_t)(millis()-start)>=ms) return true;
   vTaskDelay(1);
 } while(true);
}
void hidWorker(void*) {
 keyboard.begin();
 uint8_t route=0; bool connectedBefore=false;
 uint32_t connectedAt=0,seenEpoch=epoch.load();
 for(;;) {
   uint8_t next=desiredOutput(); bool connected=outputConnected(next);
   if(next!=route||!connected) {
     ready=false;
     if(route!=next||connectedBefore) {
       if(route) releaseOutput(route);
       epoch.fetch_add(1); xQueueReset(jobs);
     }
     route=next; activeOutput=route; connectedBefore=false;
   }
   if(!connected) { busy=false; vTaskDelay(1); continue; }
   if(!connectedBefore) {
     if(!releaseOutput(route)) { vTaskDelay(1); continue; }
     connectedBefore=true; connectedAt=millis();
   }
   if((uint32_t)(millis()-connectedAt)<CONNECT_SETTLE_MS) { vTaskDelay(1); continue; }
   if(seenEpoch!=epoch.load()) {
     ready=false;
     if(!releaseOutput(route)) { vTaskDelay(1); continue; }
     seenEpoch=epoch.load();
   }
   ready=true;
   Job j;
   if(xQueueReceive(jobs,&j,pdMS_TO_TICKS(5))!=pdTRUE) continue;
   if(j.epoch!=epoch.load()) continue;
   busy=true; bool ok=true;
   for(int i=0;i<j.macro.count;i++) {
     if(!waitSafe(0,j.epoch)) { ok=false; break; }
     Step st=j.macro.steps[i];
     if(st.kind=='W') { if(!waitSafe(st.ms,j.epoch)) { ok=false; break; } continue; }
     if(route==1) ok=st.kind=='K'?usbKeyboard.key(st.code,st.mods):usbKeyboard.media(st.code);
     else if(st.kind=='K') keyboard.press((uint8_t)st.code,st.mods);
     else keyboard.press(st.code);
     bool keep=ok&&waitSafe(HOLD_MS,j.epoch);
     bool released=releaseOutput(route);
     if(!keep||!released||!waitSafe(GAP_MS,j.epoch)) { ok=false; break; }
   }
   if(!releaseOutput(route)) ok=false;
   busy=false;
   if(!ok) {
     ready=false; epoch.fetch_add(1); xQueueReset(jobs);
     connectedBefore=false; // retry release before accepting new work
   }
 }
}
void logButton(uint8_t base,bool pressed) {
  if(!trace) return;
  String name=base==11?"ENC":String("K")+String(base/3+1);
  say(String(millis())+"ms INPUT "+name+(pressed?" DOWN":" UP"));
}
void scanButtons(uint32_t now) {
  for(auto& b:buttons) {
    bool raw=digitalRead(b.pin)==LOW;
    if(raw!=b.raw) { b.raw=raw; b.changed=now; }
    // EC11 push: one event per debounced press. No long/double recognition.
    if(b.base==11) {
      if(b.raw!=b.stable&&(uint32_t)(now-b.changed)>=DEBOUNCE_MS) {
        b.stable=b.raw;
        logButton(b.base,b.stable);
        if(b.stable) fire(11);
      }
      continue;
    }
    if(b.raw!=b.stable&&(uint32_t)(now-b.changed)>=DEBOUNCE_MS) {
      b.stable=b.raw;
      logButton(b.base,b.stable);
      if(b.stable) {
        b.second=b.pending&&(uint32_t)(now-b.up)<=DOUBLE_MS;
        if(b.pending&&!b.second) { fire(b.base); b.pending=false; }
        b.down=now; b.held=false;
      } else {
        if(!b.held) {
          if(b.second) { fire(b.base+2); b.pending=false; }
          else { b.pending=true; b.up=now; }
        }
        b.second=false;
      }
    }
    if(b.stable&&!b.held&&(uint32_t)(now-b.down)>=LONG_MS) {
      // First short + second long are distinct actions.
      if(b.second&&b.pending) fire(b.base);
      b.pending=false; b.second=false; b.held=true; fire(b.base+1);
    }
    if(b.pending&&!b.stable&&!b.raw&&(uint32_t)(now-b.up)>DOUBLE_MS) { fire(b.base); b.pending=false; }
  }
}
void ARDUINO_ISR_ATTR encoderISR() {
  uint8_t state=(digitalRead(PIN_A)<<1)|digitalRead(PIN_B);
  static const int8_t table[16]={0,-1,1,0,1,0,0,-1,-1,0,0,1,0,1,-1,0};
  portENTER_CRITICAL_ISR(&encMux);
  uint8_t old=encPrevious; encPrevious=state;
  if((old^state)==3) encDelta=0;
  else { int d=table[(old<<2)|state]; if(encDelta<4096&&encDelta>-4096) encDelta+=d; }
  portEXIT_CRITICAL_ISR(&encMux);
}
void scanEncoder() {
  portENTER_CRITICAL(&encMux); int32_t d=encDelta; encDelta=0; portEXIT_CRITICAL(&encMux);
  encRemainder+=d;
  int budget=32;
  while(abs(encRemainder)>=encoderEdges&&budget-->0) {
    int dir=encRemainder>0?1:-1; encRemainder-=dir*encoderEdges;
    fire(dir*encoderDirection>0?9:10);
  }
}
void showMapping(int id) { say(String("SET ")+slots[id]+" "+scripts[id]); }
void help() {
  say("HELP | GET [slot] | SET slot script | SAVE | LOAD | RESET | STATUS | STOP");
  say("MODE AUTO/USB/BLE (RAM; SAVE persists) | MODE (read)");
  say("TEST slot | TRACE ON/OFF | ENCODER 2/4 NORMAL/REVERSE");
  say("v2.2: TRACE is ON after every boot; INPUT=debounced edge, EVENT=gesture/trigger.");
  say("Slots: K1.S/L/D K2.S/L/D K3.S/L/D ENC.CW ENC.CCW ENC.S");
  say("Web: hold K1+K3 during power-on/reset to enable Wi-Fi; idle timeout 5 minutes.");
  say("Connect S3-MacroPad-Setup (MacroPad2026), open http://192.168.4.1");
  say("Script: NONE or K:CTRL+C;W:100;K:CTRL+V or M:PLAY_PAUSE");
  say("K: one A-Z/0-9/F1-F24/named/raw 0x04..0xE7 key + CTRL/SHIFT/ALT/GUI etc");
  say("M: PLAY_PAUSE PLAY PAUSE STOP NEXT PREV MUTE VOLUP VOLDOWN BRIGHTUP BRIGHTDOWN or 0xNN");
  say("W:0..60000 ms; max 64 steps, 768 chars, 5 minutes. SET is RAM; SAVE persists.");
  say("RESET restores RAM defaults; SAVE to persist. LOAD discards RAM edits. STOP cancels all macros.");
}
void command(String line) {
  line.trim(); if(!line.length()) return;
  int sp=line.indexOf(' '); String cmd=sp<0?line:line.substring(0,sp); cmd.toUpperCase();
  String arg=sp<0?"":line.substring(sp+1); arg.trim(); arg.toUpperCase();
  if(cmd=="HELP"&&arg=="") help();
  else if(cmd=="STATUS"&&arg=="") {
    say(String("mode=")+modeName(outputMode.load())+" active="+modeName(activeOutput.load())+" usbMounted="+tud_mounted());
    say(String("ready=")+ready.load()+" busy="+busy.load()+" queued="+uxQueueMessagesWaiting(jobs)+" dropped="+dropped+" ignored="+ignored+" dirty="+dirty+" nvs="+storageOK+" web="+webReady.load());
  } else if(cmd=="MODE") {
    if(arg=="") say(String("MODE ")+modeName(outputMode.load()));
    else if(arg=="AUTO"||arg=="USB"||arg=="BLE") {
      ready=false; stopMacros(); outputMode=arg=="USB"?1:arg=="BLE"?2:0;
      dirty=true; revision++; say("OK mode changed in RAM; SAVE to persist");
    } else say("ERR MODE AUTO/USB/BLE");
  } else if(cmd=="GET") {
    if(arg=="") { say(String("ENCODER ")+encoderEdges+(encoderDirection==1?" NORMAL":" REVERSE")); for(int i=0;i<SLOT_COUNT;i++) showMapping(i); }
    else { int id=slotId(arg); if(id<0) say("ERR slot"); else showMapping(id); }
  } else if(cmd=="SET") {
    int p=arg.indexOf(' '); int id=p<0?-1:slotId(arg.substring(0,p)); Macro m; String error;
    String script=p<0?"":arg.substring(p+1); script.trim();
    if(id<0) say("ERR slot");
    else if(!parseMacro(script,m,error)) say("ERR "+error);
    else { scripts[id]=script; mappings[id]=m; dirty=true; revision++; say("OK RAM; SAVE to persist"); }
  } else if(cmd=="SAVE"&&arg=="") say(saveConfig()?"OK saved":"ERR NVS save");
  else if(cmd=="LOAD"&&arg=="") { stopMacros(); say(loadConfig()?"OK loaded":"ERR missing/invalid NVS; RAM unchanged"); }
  else if(cmd=="RESET"&&arg=="") { stopMacros(); loadDefaults(); say("OK defaults in RAM; SAVE to persist"); }
  else if(cmd=="STOP"&&arg=="") { stopMacros(); say("OK stop requested"); }
  else if(cmd=="TEST") { int id=slotId(arg); if(id<0) say("ERR slot"); else if(!ready) say("ERR output not ready"); else { fire(id); say("OK trigger requested; STATUS shows drops"); } }
  else if(cmd=="TRACE"&&(arg=="ON"||arg=="OFF")) { trace=arg=="ON"; say("OK"); }
  else if(cmd=="ENCODER") {
    if(arg=="2 NORMAL"||arg=="4 NORMAL"||arg=="2 REVERSE"||arg=="4 REVERSE") {
      encoderEdges=arg[0]-'0'; encoderDirection=arg.endsWith("REVERSE")?-1:1;
      encRemainder=0; portENTER_CRITICAL(&encMux); encDelta=0; portEXIT_CRITICAL(&encMux);
      dirty=true; revision++; say("OK RAM; SAVE to persist");
    } else say("ERR ENCODER 2/4 NORMAL/REVERSE");
  } else say("ERR command; HELP");
}
void serviceSerial() {
  // Bounded RX/TX work; disconnected/slow monitor never blocks input scanning.
  for(int n=0;n<64&&Serial.available();n++) {
    char c=Serial.read();
    if(c=='\r'||c=='\n') {
      if(rxOverflow) say("ERR line too long; ignored"); else if(rx.length()) command(rx);
      rx=""; rxOverflow=false;
    } else if(!rxOverflow) {
      if(rx.length()>=MAX_SCRIPT+32) { rxOverflow=true; rx=""; }
      else if(c>=32&&c<=126) rx+=c;
    }
  }
  if(!Serial) { tx=""; txPos=0; return; }
  int room=Serial.availableForWrite();
  if(room>0&&txPos<tx.length()) {
    size_t n=tx.length()-txPos; if(n>64) n=64; if(n>(size_t)room) n=room;
    txPos+=Serial.write((const uint8_t*)tx.c_str()+txPos,n);
    if(txPos==tx.length()) { tx=""; txPos=0; }
  }
}
// Escaped literals avoid Arduino prototype generation inside JavaScript.
const char CONFIG_PAGE[] PROGMEM=
"<!doctype html>\n"
"<html lang=\"zh-CN\"><head><meta charset=\"utf-8\"><meta name=\"viewport\" content=\"width=device-width,initial-scale=1\"><title>MacroPad · 按键配置</title>\n"
"<style>\n"
":root{font-family:system-ui,-apple-system,\"Segoe UI\",sans-serif;color:#22302d;background:#f4f6f2;font-synthesis:none;--green:#245c48;--line:#dce3da;--muted:#6a786f}*{box-sizing:border-box}body{margin:0}button,input,select,textarea{font:inherit}button{cursor:pointer;border:1px solid var(--line);border-radius:9px;background:white;padding:10px 15px;color:inherit}button:hover{background:#edf3eb}button:disabled{opacity:.45;cursor:default}button.primary{background:var(--green);color:white;border-color:var(--green)}button.danger{color:#a44331}button:focus-visible,input:focus-visible,select:focus-visible,textarea:focus-visible{outline:3px solid #8ebba3;outline-offset:2px}main{max-width:1120px;margin:auto;padding:38px 28px 150px}.top{display:flex;align-items:center;justify-content:space-between;gap:16px}.brand{font-weight:750;letter-spacing:.08em;font-size:15px}.brand i{display:inline-grid;place-items:center;background:var(--green);color:white;width:30px;height:30px;border-radius:9px;font-style:normal;margin-right:10px}.pill{background:#e6ece2;color:#51634f;padding:8px 12px;border-radius:30px;font-size:12px}.intro{margin:42px 0 28px;display:flex;align-items:end;justify-content:space-between;gap:20px}h1{font-size:34px;letter-spacing:-1px;margin:0 0 12px}p{line-height:1.7;margin:8px 0;color:var(--muted)}.eyebrow{font-size:11px;color:var(--green);font-weight:700;letter-spacing:.14em;margin-bottom:12px}.grid{display:grid;grid-template-columns:repeat(3,1fr);gap:18px}.card{background:white;border:1px solid var(--line);border-radius:16px;overflow:hidden}.card-head{padding:23px 22px 18px;display:flex;align-items:center;justify-content:space-between}.card h2{margin:0;font-size:18px}.keycap{display:grid;place-items:center;border:1px solid #cdd8ca;border-bottom:4px solid #cdd8ca;border-radius:10px;width:43px;height:43px;background:#f7f9f4;font-size:14px;font-weight:700}.slot{border-top:1px solid #edf0ea;width:100%;border-radius:0;border-left:0;border-right:0;border-bottom:0;display:flex;align-items:center;justify-content:space-between;padding:18px 22px;text-align:left;gap:10px}.slot small{display:block;color:var(--muted);font-size:12px;margin-bottom:6px}.slot strong{font-size:14px;font-weight:600;display:block;max-width:220px;overflow:hidden;white-space:nowrap;text-overflow:ellipsis}.arrow{color:#8b9c8d;font-size:22px}.encoder{margin-top:18px;display:grid;grid-template-columns:190px 1fr;align-items:center}.encoder .knob{width:43px;height:43px;border-radius:50%;border:5px double #869c84;background:#f2f6ef;display:grid;place-items:center}.encoder-slots{display:grid;grid-template-columns:repeat(3,1fr)}.encoder .slot{border-top:0;border-left:1px solid #edf0ea}.lower{display:flex;align-items:start;justify-content:space-between;gap:25px;margin-top:25px}details{color:var(--muted);font-size:13px}summary{cursor:pointer;padding:8px 0}.settings{display:flex;gap:18px;margin-top:10px}label{font-size:13px;color:#536354}select,input,textarea{border:1px solid #d3ddce;border-radius:8px;background:#fff;padding:9px;max-width:100%;color:#22302d}label select{display:block;margin-top:6px}.foot{font-size:12px;margin-top:25px}.bar{position:fixed;bottom:0;left:0;right:0;background:#ffffffed;border-top:1px solid var(--line);backdrop-filter:blur(12px);z-index:2}.bar-inner{max-width:1120px;margin:auto;display:flex;justify-content:space-between;align-items:center;padding:16px 28px;gap:15px}.bar-actions{display:flex;gap:8px;flex-wrap:wrap}.message{font-size:13px;line-height:1.6}.message.error{color:#b03e2c}.muted{color:var(--muted)}dialog{width:min(760px,calc(100% - 24px));border:1px solid var(--line);border-radius:18px;padding:0;max-height:90vh;color:#22302d;box-shadow:0 24px 90px #142b3233}dialog::backdrop{background:#12291c66;backdrop-filter:blur(3px)}.modal-head{padding:24px;border-bottom:1px solid var(--line);display:flex;align-items:center;justify-content:space-between}.modal-head h2{margin:0;font-size:21px}.modal-body{padding:20px 24px;max-height:57vh;overflow:auto}.modal-foot{display:flex;justify-content:space-between;gap:12px;padding:18px 24px;border-top:1px solid var(--line)}.step{border:1px solid var(--line);border-radius:12px;padding:14px;margin-bottom:12px;background:#f8faf5}.step-top{display:flex;align-items:center;gap:8px;margin-bottom:12px}.step-top select{flex:1}.index{font-size:12px;color:#7a8978}.icon{padding:6px 10px}.fields{display:flex;gap:9px;align-items:center;flex-wrap:wrap}.fields select{flex:1;min-width:145px}.mods{display:flex;gap:8px;flex-wrap:wrap;margin-top:12px}.mods label{display:flex;align-items:center;gap:4px;font-size:12px}.mods input{accent-color:var(--green)}.add{display:flex;gap:8px;flex-wrap:wrap}.empty{padding:26px 0;text-align:center;color:var(--muted)}.preview{font-size:12px;white-space:pre-wrap;word-break:break-all;margin-top:14px;color:var(--muted)}.modal-error{font-size:13px;color:#b03e2c;margin:10px 0}.sr{position:absolute;width:1px;height:1px;padding:0;overflow:hidden;clip:rect(0,0,0,0)}\n"
"@media(max-width:760px){main{padding:22px 16px 200px}.intro{margin-top:30px;display:block}h1{font-size:29px}.grid{grid-template-columns:1fr}.encoder{grid-template-columns:1fr}.encoder-slots{grid-template-columns:1fr}.encoder .slot{border-top:1px solid #edf0ea;border-left:0}.lower{display:block}.lower>button{margin-top:16px}.bar-inner{padding:12px 16px;flex-wrap:wrap}.message{width:100%}.bar-actions{width:100%}.bar-actions button{flex:1}.bar-actions #saveExit{flex-basis:100%}.modal-body{padding:16px}.modal-head,.modal-foot{padding:18px}.settings{flex-wrap:wrap}.slot strong{max-width:75vw}.intro p{font-size:14px}}\n"
"</style></head><body><main>\n"
"<header class=\"top\"><div class=\"brand\"><i>M</i> MACROPAD</div><span id=\"connection\" class=\"pill\">正在连接设备…</span></header>\n"
"<section class=\"intro\"><div><div class=\"eyebrow\">ESP32-S3 / 个人控制台</div><h1>把常用操作，交给指尖。</h1><p>选择一个动作，设置按键、快捷键或连续宏。保存后，设备会记住你的习惯。</p></div><button id=\"stop\" class=\"danger\">停止正在执行的宏</button></section>\n"
"<div id=\"cards\" class=\"grid\"></div>\n"
"<section class=\"card encoder\"><div class=\"card-head\"><h2>旋钮</h2><span class=\"knob\">↻</span></div><div id=\"encoder\" class=\"encoder-slots\"></div></section>\n"
"<div class=\"lower\"><details><summary>旋钮与连接设置</summary><div class=\"settings\"><label>输出模式<select id=\"mode\"><option value=\"0\">自动（USB 优先）</option><option value=\"1\">仅 USB</option><option value=\"2\">仅蓝牙</option></select></label><label>每格边沿<select id=\"edges\"><option value=\"4\">4（默认）</option><option value=\"2\">2（两格才响应时尝试）</option></select></label><label>旋转方向<select id=\"direction\"><option value=\"1\">正常</option><option value=\"-1\">反向</option></select></label></div><p>网页用于配置，按键通过所选 USB 或蓝牙发送。自动模式下，电脑识别 USB 后优先使用 USB；USB 保持连接但挂起时暂停输出；若系统断开 USB，自动模式会转向蓝牙。Wi-Fi 无互联网连接是正常现象。<br>Windows 常用 Ctrl；Mac 常用 Cmd。实际快捷键由系统与应用决定。</p></details><button id=\"defaults\">恢复默认配置</button></div>\n"
"<p class=\"foot\"><span id=\"idle\">配置模式：5 分钟无操作将关闭 Wi-Fi，键盘按所选模式继续工作。</span><br>三个按钮：短按 / 长按 / 双击　·　旋钮：左转 / 右转 / 单击<br>短按需等待双击识别窗口；旋钮单击无需等待。连续宏按顺序执行。</p>\n"
"</main>\n"
"<footer class=\"bar\"><div class=\"bar-inner\"><div id=\"message\" class=\"message\" role=\"status\" aria-live=\"polite\">正在读取设备配置…</div><div class=\"bar-actions\"><button id=\"reload\">重新读取</button><button id=\"save\" disabled>保存并继续</button><button id=\"saveExit\" class=\"primary\" disabled>保存并退出配置</button></div></div></footer>\n"
"<dialog id=\"editor\"><div class=\"modal-head\"><h2 id=\"editorTitle\">编辑动作</h2><button id=\"closeEditor\" aria-label=\"关闭编辑\">×</button></div><div class=\"modal-body\"><p>一个步骤是单键或快捷键；添加多个步骤即可组成连续宏。</p><div id=\"steps\"></div><div class=\"add\"><button data-add=\"K\">＋ 按键 / 快捷键</button><button data-add=\"M\">＋ 媒体键</button><button data-add=\"W\">＋ 等待</button><button id=\"clearSteps\">不执行动作</button></div><div id=\"editorError\" class=\"modal-error\" role=\"alert\"></div><details><summary>查看宏内容</summary><div id=\"preview\" class=\"preview\"></div></details></div><div class=\"modal-foot\"><button id=\"test\">测试已保存动作</button><button id=\"done\" class=\"primary\">完成编辑</button></div></dialog>\n"
"<script>\n"
"'use strict';\n"
"const $=id=>document.getElementById(id);\n"
"const ids=['K1.S','K1.L','K1.D','K2.S','K2.L','K2.D','K3.S','K3.L','K3.D','ENC.CW','ENC.CCW','ENC.S'];\n"
"const labels=['短按','长按','双击'];\n"
"const media={PLAY_PAUSE:'播放 / 暂停',PLAY:'播放',PAUSE:'暂停',STOP:'停止播放',NEXT:'下一曲',PREV:'上一曲',MUTE:'静音',VOLUP:'音量增加',VOLDOWN:'音量减小',BRIGHTUP:'亮度增加',BRIGHTDOWN:'亮度减小'};\n"
"const namedKeys={ENTER:'回车',ESC:'Esc',TAB:'Tab',SPACE:'空格',BACKSPACE:'退格',DELETE:'Delete',INSERT:'Insert',HOME:'Home',END:'End',PAGEUP:'Page Up',PAGEDOWN:'Page Down',UP:'↑',DOWN:'↓',LEFT:'←',RIGHT:'→',CAPSLOCK:'Caps Lock',PRINTSCREEN:'Print Screen',MINUS:'-',EQUAL:'=',COMMA:',',DOT:'.',SLASH:'/',BACKSLASH:'\\\\',SEMICOLON:';',APOSTROPHE:\"'\",LEFTBRACE:'[',RIGHTBRACE:']',GRAVE:'`'};\n"
"const mods={CTRL:'Ctrl',SHIFT:'Shift',ALT:'Alt / Option',GUI:'Win / Cmd',RCTRL:'右 Ctrl',RSHIFT:'右 Shift',RALT:'右 Alt',RGUI:'右 Win / Cmd'};\n"
"const aliases={LCTRL:'CTRL',LSHIFT:'SHIFT',LALT:'ALT',OPTION:'ALT',LGUI:'GUI',WIN:'GUI',CMD:'GUI'};\n"
"const keys=[...Object.keys(namedKeys),...'ABCDEFGHIJKLMNOPQRSTUVWXYZ',...'0123456789',...Array.from({length:24},(_,i)=>'F'+(i+1)),...Object.keys(mods)];\n"
"let config=null,draft={},unsaved=false,working=false,active=null,editing=[],finished=false,activityAt=0,activitySent=0,lastActivityPing=0;\n"
"function el(tag,props={},text){let n=document.createElement(tag);Object.assign(n,props);if(text!==undefined)n.textContent=text;return n;}\n"
"function message(text,error=false){$('message').textContent=text;$('message').className='message'+(error?' error':'');}\n"
"function mark(){unsaved=true;message('有未保存的修改');$('save').disabled=$('saveExit').disabled=working||!config;}\n"
"function summary(script){if(!script||script==='NONE')return '不执行动作';const parts=script.split(';');if(parts.length>1)return '连续宏 · '+parts.length+' 步';const [t,v]=parts[0].split(':');return t==='M'?(media[v]||'媒体键 '+v):t==='W'?'等待 '+v+' 毫秒':v.replaceAll('GUI','Win / Cmd');}\n"
"function row(id,label){const b=el('button',{className:'slot',type:'button',disabled:!config});b.setAttribute('aria-label',label+'，'+summary(draft[id]));const box=el('span');box.append(el('small',{},label),el('strong',{},summary(draft[id])));b.append(box,el('span',{className:'arrow'},'›'));b.onclick=()=>openEditor(id);return b;}\n"
"function render(){const cards=$('cards');cards.replaceChildren();for(const [position,k] of [2,1,3].entries()){const c=el('section',{className:'card'}),h=el('div',{className:'card-head'});h.append(el('h2',{},'按钮 '+(position+1)),el('span',{className:'keycap'},'K'+(position+1)));c.append(h);['S','L','D'].forEach((t,i)=>c.append(row('K'+k+'.'+t,labels[i])));cards.append(c);}const enc=$('encoder');enc.replaceChildren(row('ENC.CCW','左转'),row('ENC.CW','右转'),row('ENC.S','单击'));}\n"
"async function request(path,data){const controller=new AbortController(),timer=setTimeout(()=>controller.abort(),12000);const options={cache:'no-store',signal:controller.signal};if(data){options.method='POST';options.headers={'X-MacroPad':'1','Content-Type':'application/x-www-form-urlencoded'};options.body=new URLSearchParams(data);}try{const response=await fetch(path,options);const result=await response.json();if(!response.ok)throw new Error(result.error||'设备请求失败');return result;}catch(e){if(e.name==='AbortError')throw Error('连接超时，请确认已连接设备热点');throw e;}finally{clearTimeout(timer);}}\n"
"function status(data){if(typeof data.remaining==='number')$('idle').textContent='配置 Wi-Fi 将在约 '+Math.ceil(data.remaining/1000)+' 秒无操作后关闭；状态刷新不会延长时间。';$('connection').textContent=data.ready?(data.active===1?'USB 已就绪':'蓝牙已就绪')+(data.busy?' · 宏执行中':''):'所选输出未就绪 · 可配置';}\n"
"function accept(data){config=data;draft=Object.fromEntries(data.slots.map(s=>[s.id,s.script]));$('mode').value=data.mode;$('edges').value=data.edges;$('direction').value=data.direction;unsaved=false;render();status(data);message(data.dirty?'设备有未写入的配置，请点击保存':'配置已同步 · 断电保存');$('save').disabled=$('saveExit').disabled=false;}\n"
"async function load(){if(working)return;working=true;document.querySelector('main').inert=true;$('reload').disabled=true;$('save').disabled=$('saveExit').disabled=true;try{accept(await request('/api/config'));}catch(e){message('读取失败：'+e.message+'。请连接设备热点后重新读取。',true);}finally{working=false;document.querySelector('main').inert=false;$('reload').disabled=false;$('save').disabled=$('saveExit').disabled=!config||finished;}}\n"
"function selectOptions(values,current,display){const s=el('select');values.forEach(v=>s.append(el('option',{value:v},display[v]||v)));if(!values.includes(current))s.append(el('option',{value:current},'自定义 '+current));s.value=current;return s;}\n"
"function parse(script){if(script==='NONE')return [];return script.split(';').map(token=>{token=token.trim();const type=token[0],arg=token.slice(2).trim();if(type!=='K')return {type,value:type==='W'?String(Number(arg)):arg,mods:[]};const parts=arg.split('+').map(x=>x.trim()).map(x=>aliases[x]||x);let modifiers=parts.filter(x=>Object.hasOwn(mods,x)),key=parts.find(x=>!Object.hasOwn(mods,x));if(!key)key=modifiers.shift()||'SPACE';return {type,value:key,mods:modifiers};});}\n"
"function serialize(steps){return steps.length?steps.map(s=>s.type+':'+(s.type==='K'?[...s.mods,s.value].join('+'):s.value)).join(';'):'NONE';}\n"
"function validate(steps){if(steps.length>64)throw Error('最多 64 个步骤');let duration=0;for(const s of steps){if(!['K','M','W'].includes(s.type))throw Error('步骤类型无效');const value=s.value.trim().toUpperCase();if(s.type==='W'){if(!/^\\d+$/.test(value)||Number(value)>60000)throw Error('等待时间须为 0–60000 毫秒');duration+=Number(value);}else{duration+=70;if(s.type==='M'&&!Object.hasOwn(media,value)&&!/^0X[0-9A-F]{1,4}$/.test(value))throw Error('请选择媒体键或填写十六进制 Usage');if(s.type==='M'&&/^0X/.test(value)&&Number(value)<1)throw Error('媒体 Usage 不能为 0');if(s.type==='K'&&!keys.includes(value)&&!(/^0X[0-9A-F]{1,2}$/.test(value)&&Number(value)>=4&&Number(value)<=231))throw Error('请选择按键或填写 0x04–0xE7');}s.value=value;}if(duration>300000)throw Error('单个宏最多 5 分钟');if(serialize(steps).length>768)throw Error('宏内容过长，最多 768 字符');}\n"
"function updatePreview(){$('preview').textContent=serialize(editing);$('test').disabled=unsaved||!config?.ready||serialize(editing)!==draft[active];}\n"
"function renderSteps(){const list=$('steps');list.replaceChildren();$('editorError').textContent='';if(!editing.length)list.append(el('div',{className:'empty'},'此动作不执行任何操作'));editing.forEach((s,index)=>{const card=el('div',{className:'step'}),top=el('div',{className:'step-top'}),type=selectOptions(['K','M','W'],s.type,{K:'按键 / 快捷键',M:'媒体键',W:'等待'});type.setAttribute('aria-label','步骤 '+(index+1)+' 类型');type.onchange=()=>{editing[index]={type:type.value,value:type.value==='K'?'SPACE':type.value==='M'?'PLAY_PAUSE':'300',mods:[]};renderSteps();};top.append(el('span',{className:'index'},String(index+1).padStart(2,'0')),type);[['↑',-1],['↓',1],['×',0]].forEach(([text,delta])=>{const b=el('button',{className:'icon',type:'button'},text);b.setAttribute('aria-label',delta===0?'删除步骤':delta<0?'上移步骤':'下移步骤');b.disabled=delta!==0&&(index+delta<0||index+delta>=editing.length);b.onclick=()=>{if(!delta)editing.splice(index,1);else [editing[index],editing[index+delta]]=[editing[index+delta],editing[index]];renderSteps();};top.append(b);});card.append(top);const fields=el('div',{className:'fields'});if(s.type==='W'){const input=el('input',{type:'number',min:'0',max:'60000',value:s.value});input.setAttribute('aria-label','等待毫秒数');input.oninput=()=>{s.value=input.value;updatePreview();};fields.append(input,el('span',{},'毫秒'));}else{const values=s.type==='K'?keys:Object.keys(media),display=s.type==='K'?{...namedKeys,...mods}:media;const selector=selectOptions([...values,'CUSTOM'],values.includes(s.value)?s.value:'CUSTOM',{...display,CUSTOM:'自定义 HID 值…'});selector.setAttribute('aria-label','步骤 '+(index+1)+(s.type==='K'?' 按键':' 媒体键'));const custom=el('input',{value:s.value,placeholder:s.type==='K'?'例如 0x28':'例如 0xE9',hidden:selector.value!=='CUSTOM',maxLength:6});custom.setAttribute('aria-label','自定义 HID 值');selector.onchange=()=>{custom.hidden=selector.value!=='CUSTOM';s.value=selector.value==='CUSTOM'?custom.value:selector.value;updatePreview();};custom.oninput=()=>{s.value=custom.value.toUpperCase();updatePreview();};fields.append(selector,custom);}card.append(fields);if(s.type==='K'){const box=el('div',{className:'mods'});Object.entries(mods).forEach(([value,label])=>{const l=el('label'),check=el('input',{type:'checkbox',checked:s.mods.includes(value)});check.onchange=()=>{s.mods=check.checked?[...s.mods,value]:s.mods.filter(x=>x!==value);updatePreview();};l.append(check,document.createTextNode(label));box.append(l);});card.append(box);}list.append(card);});updatePreview();}\n"
"function openEditor(id){active=id;editing=parse(draft[id]);$('editorTitle').textContent=id.startsWith('K')?'按钮 '+([2,1,3].indexOf(Number(id[1]))+1)+' · '+labels[['S','L','D'].indexOf(id.split('.')[1])]:'旋钮 · '+({'ENC.CW':'右转','ENC.CCW':'左转','ENC.S':'单击'}[id]);renderSteps();$('editor').showModal();}\n"
"$('closeEditor').onclick=()=>$('editor').close();\n"
"document.querySelectorAll('[data-add]').forEach(b=>b.onclick=()=>{if(editing.length>=64){$('editorError').textContent='最多 64 个步骤';return;}editing.push({type:b.dataset.add,value:b.dataset.add==='K'?'SPACE':b.dataset.add==='M'?'PLAY_PAUSE':'300',mods:[]});renderSteps();});\n"
"$('clearSteps').onclick=()=>{editing=[];renderSteps();};\n"
"$('done').onclick=()=>{try{validate(editing);const script=serialize(editing);if(draft[active]!==script){draft[active]=script;mark();render();}$('editor').close();}catch(e){$('editorError').textContent=e.message;}};\n"
"$('test').onclick=async()=>{try{await request('/api/test',{slot:active});$('editorError').textContent='已触发保存的动作';}catch(e){$('editorError').textContent=e.message;}};\n"
"async function saveToDevice(exit){if(!config||working||finished)return;working=true;document.querySelector('main').inert=true;$('reload').disabled=true;$('save').disabled=$('saveExit').disabled=true;try{const data={revision:config.revision,mode:$('mode').value,edges:$('edges').value,direction:$('direction').value,exit:exit?'1':'0'};ids.forEach(id=>{validate(parse(draft[id]));data[id]=draft[id];});accept(await request('/api/save',data));if(exit){finished=true;$('connection').textContent='配置已完成';$('idle').textContent='再次配置：按住 K1＋K3 开机，再连接设备热点。';message('配置已保存，Wi-Fi 即将关闭；键盘按所选模式继续工作。');}else message('已保存到设备 · 可以继续配置');}catch(e){message('保存失败：'+e.message+'；若网络已断开，请重新进入配置模式并读取确认。',true);}finally{working=false;document.querySelector('main').inert=finished;$('reload').disabled=finished;$('save').disabled=$('saveExit').disabled=!config||finished;}}\n"
"$('save').onclick=()=>saveToDevice(false);\n"
"$('saveExit').onclick=()=>saveToDevice(true);\n"
"$('reload').onclick=()=>{if(!unsaved||confirm('放弃页面上未保存的修改，重新读取设备？'))load();};\n"
"$('defaults').onclick=()=>{if(!config||working)return;if(confirm('将页面恢复为默认配置？点击保存按钮后才会生效。')){draft=Object.fromEntries(config.slots.map(s=>[s.id,s.default]));$('mode').value='0';$('edges').value='4';$('direction').value='1';mark();render();}};\n"
"$('mode').onchange=$('edges').onchange=$('direction').onchange=mark;\n"
"$('stop').onclick=async()=>{try{await request('/api/stop',{});message('已请求停止当前宏并清空队列');}catch(e){message(e.message,true);}};\n"
"window.addEventListener('beforeunload',e=>{if(unsaved){e.preventDefault();e.returnValue='';}});\n"
"// Only real interaction renews the device timeout. An idle open tab does not.\n"
"for(const event of ['pointerdown','keydown','input','change','scroll'])document.addEventListener(event,e=>{if(e.isTrusted&&!finished)activityAt=Date.now();},{capture:true,passive:true});\n"
"render();load();setInterval(async()=>{if(working||!config||finished)return;try{if(activityAt>activitySent&&Date.now()-lastActivityPing>=10000){const sent=activityAt;await request('/api/activity',{});activitySent=sent;lastActivityPing=Date.now();}if(finished)return;const data=await request('/api/status');if(finished)return;status(data);config.ready=data.ready;}catch{if(finished)return;$('connection').textContent='配置连接中断';$('idle').textContent='若已自动关闭 Wi-Fi：按住 K1＋K3 重新开机进入配置。未保存的页面修改不会自动写入设备。';}},4000);\n"
"</script></body></html>\n";

// All configuration access from the web task uses configMutex. Networking and
// parsing happen outside that lock; BLE remains owned exclusively by hidWorker.
String jsonString(const String& input) {
  String out="\"";
  for(unsigned i=0;i<input.length();i++) {
    unsigned char c=input[i];
    if(c=='"'||c=='\\') { out+='\\'; out+=(char)c; }
    else if(c<32) { char escaped[7]; snprintf(escaped,sizeof(escaped),"\\u%04x",c); out+=escaped; }
    else out+=(char)c;
  }
  return out+"\"";
}
void webJSON(int status,const String& value) {
  server.sendHeader("Cache-Control","no-store");
  server.sendHeader("X-Content-Type-Options","nosniff");
  server.send(status,"application/json; charset=utf-8",value);
}
void webError(int status,const String& value) { webJSON(status,"{\"error\":"+jsonString(value)+"}"); }
bool webWriteAllowed() {
  // Requiring a custom header prevents a third-party web form from changing
  // mappings. Do not enable CORS; preflight requests receive 404.
  if(server.header("X-MacroPad")!="1") { webError(403,"请使用设备配置页面"); return false; }
  if(webExitPending) { webError(409,"配置已退出，需按住 K1+K3 重新开机进入"); return false; }
  webLastActivity=millis();
  return true;
}
uint32_t webIdleRemaining(uint32_t now) {
  uint32_t elapsed=(uint32_t)(now-webLastActivity);
  return elapsed>=CONFIG_IDLE_MS?0:CONFIG_IDLE_MS-elapsed;
}
String webStatus() {
  return String("{\"active\":")+activeOutput.load()+",\"ready\":"+(ready.load()?"true":"false")+",\"busy\":"+(busy.load()?"true":"false")+
    ",\"remaining\":"+webIdleRemaining(millis())+"}";
}
String webConfig() { // Caller holds configMutex.
  String out=String("{\"mode\":")+outputMode.load()+",\"active\":"+activeOutput.load()+",\"revision\":"+revision+",\"edges\":"+encoderEdges+",\"direction\":"+encoderDirection+
    ",\"ready\":"+(ready.load()?"true":"false")+",\"busy\":"+(busy.load()?"true":"false")+
    ",\"dirty\":"+(dirty?"true":"false")+",\"slots\":[";
  for(int i=0;i<SLOT_COUNT;i++) {
    if(i) out+=',';
    out+="{\"id\":"+jsonString(slots[i])+",\"script\":"+jsonString(scripts[i])+",\"default\":"+jsonString(defaults[i])+"}";
  }
  return out+"]}";
}
void webSave() {
  if(!webWriteAllowed()) return;
  uint32_t expected;
  if(!number(server.arg("revision"),0,UINT32_MAX,expected)) { webError(400,"缺少配置版本，请重新读取"); return; }
  String edge=server.arg("edges"), dir=server.arg("direction");
  if((edge!="2"&&edge!="4")||(dir!="1"&&dir!="-1")) { webError(400,"旋钮参数无效"); return; }
  String candidate[SLOT_COUNT];
  Macro check; String error;
  for(int i=0;i<SLOT_COUNT;i++) {
    if(!server.hasArg(slots[i])) { webError(400,String("缺少动作：")+slots[i]); return; }
    candidate[i]=server.arg(slots[i]); candidate[i].trim(); candidate[i].toUpperCase();
    for(unsigned j=0;j<candidate[i].length();j++) {
      char c=candidate[i][j];
      if(c<32||c>126) { webError(400,String(slots[i])+" 包含无效字符"); return; }
    }
    if(!parseMacro(candidate[i],check,error)) { webError(400,String(slots[i])+": "+error); return; }
  }
  String mode=server.arg("mode");
  if(mode!="0"&&mode!="1"&&mode!="2") { webError(400,"输出模式无效，请刷新页面"); return; }
  String body="MP3\n"+edge+"\n"+dir+"\n";
  for(int i=0;i<SLOT_COUNT;i++) body+=candidate[i]+"\n";
  body+=mode+"\n";
  String blob=String(hashText(body))+"\n"+body;
  xSemaphoreTake(configMutex,portMAX_DELAY);
  if(expected!=revision) {
    xSemaphoreGive(configMutex); webError(409,"设备配置已变化，请重新读取后再编辑"); return;
  }
  // Persist the entire validated snapshot BEFORE replacing live mappings.
  // On failure the current live configuration is retained.
  if(!storageOK||prefs.putString("config",blob)!=blob.length()) {
    xSemaphoreGive(configMutex); webError(500,"写入失败，原配置保持不变，请检查存储或重启后重试"); return;
  }
  stopMacros();
  for(int i=0;i<SLOT_COUNT;i++) { scripts[i]=candidate[i]; parseMacro(scripts[i],mappings[i],error); }
  ready=false; outputMode=mode.toInt();
  encoderEdges=edge.toInt(); encoderDirection=dir.toInt(); encRemainder=0;
  portENTER_CRITICAL(&encMux); encDelta=0; portEXIT_CRITICAL(&encMux);
  dirty=false; revision++;
  String response=webConfig();
  xSemaphoreGive(configMutex);
  webJSON(200,response);
  // Only a successfully persisted save can request shutdown. Leave time for
  // the HTTP success response to reach the browser before disabling the radio.
  if(server.arg("exit")=="1") { webExitPending=true; webExitAt=millis(); }
}
void webWorker(void*) {
  WiFi.mode(WIFI_AP);
  WiFi.softAPConfig(IPAddress(192,168,4,1),IPAddress(192,168,4,1),IPAddress(255,255,255,0));
  if(!WiFi.softAP(AP_SSID,AP_PASSWORD,1,0,2)) { WiFi.mode(WIFI_OFF); vTaskDelete(nullptr); return; }
  const char* headers[]={"X-MacroPad"}; server.collectHeaders(headers,1);
  server.on("/",HTTP_GET,[](){
    if(!webExitPending) webLastActivity=millis();
    server.sendHeader("Cache-Control","no-store");
    server.sendHeader("X-Frame-Options","DENY");
    server.send_P(200,"text/html; charset=utf-8",CONFIG_PAGE);
  });
  server.on("/api/config",HTTP_GET,[](){
    if(!webExitPending) webLastActivity=millis();
    xSemaphoreTake(configMutex,portMAX_DELAY); String response=webConfig(); xSemaphoreGive(configMutex);
    webJSON(200,response);
  });
  server.on("/api/status",HTTP_GET,[](){ webJSON(200,webStatus()); });
  // Only genuine browser interaction calls this endpoint; status polling never
  // resets the timeout. An open, untouched page must not keep Wi-Fi running.
  server.on("/api/activity",HTTP_POST,[](){ if(webWriteAllowed()) webJSON(200,"{\"ok\":true}"); });
  server.on("/api/save",HTTP_POST,webSave);
  server.on("/api/stop",HTTP_POST,[](){ if(webWriteAllowed()) { stopMacros(); webJSON(200,"{\"ok\":true}"); } });
  server.on("/api/test",HTTP_POST,[](){
    if(!webWriteAllowed()) return;
    int id=slotId(server.arg("slot"));
    if(id<0) { webError(400,"无效动作"); return; }
    if(!ready.load()) { webError(409,"所选输出尚未就绪"); return; }
    xSemaphoreTake(configMutex,portMAX_DELAY);
    uint32_t before=dropped; fire(id); bool full=dropped!=before;
    xSemaphoreGive(configMutex);
    if(full) webError(409,"宏队列已满，请稍后再试"); else webJSON(200,"{\"ok\":true}");
  });
  server.onNotFound([](){webError(404,"找不到此页面");});
  server.begin(); webLastActivity=millis(); webReady=true;
  for(;;) {
    uint32_t now=millis();
    if((webExitPending&&(uint32_t)(now-webExitAt)>=1500)||
       (!webExitPending&&webIdleRemaining(now)==0)) break;
    server.handleClient(); vTaskDelay(1);
  }
  server.stop();
  // WIFI_OFF calls esp_wifi_stop / deinit in core 3.3.12, not just AP disconnect.
  // Retry if the driver reports failure; BLE and the input task remain running.
  while(!WiFi.mode(WIFI_OFF)) vTaskDelay(pdMS_TO_TICKS(100));
  webReady=false;
  vTaskDelete(nullptr);
}

bool bootConfigRequested() {
  // Require both buttons continuously low for 120ms. Releasing either aborts.
  // This check runs only at boot, so normal K1/K3 macros are not repurposed.
  for(uint8_t i=0;i<24;i++) {
    if(digitalRead(4)!=LOW||digitalRead(6)!=LOW) return false;
    delay(5);
  }
  return digitalRead(4)==LOW&&digitalRead(6)==LOW;
}

void setup() {
  usbKeyboard.hid.begin(); USB.begin();
  Serial.begin(115200); rx.reserve(MAX_SCRIPT+32); tx.reserve(16384);
  pinMode(4,INPUT_PULLUP); pinMode(6,INPUT_PULLUP);
  bool configRequested=bootConfigRequested();
  // On a normal boot Wi-Fi is never initialized, and no HTTP task is allocated.
  for(auto& b:buttons) { pinMode(b.pin,INPUT_PULLUP); b.raw=b.stable=digitalRead(b.pin)==LOW; b.changed=b.down=millis(); b.held=b.stable; }
  pinMode(PIN_A,INPUT_PULLUP); pinMode(PIN_B,INPUT_PULLUP);
  encPrevious=(digitalRead(PIN_A)<<1)|digitalRead(PIN_B);
  attachInterrupt(digitalPinToInterrupt(PIN_A),encoderISR,CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_B),encoderISR,CHANGE);
  loadDefaults(); storageOK=prefs.begin("macropad",false); loadConfig();
  jobs=xQueueCreate(QUEUE_SIZE,sizeof(Job));
  configMutex=xSemaphoreCreateMutex();
  if(!jobs||!configMutex||xTaskCreate(hidWorker,"hid-output",6144,nullptr,1,nullptr)!=pdPASS) {
    while(true) { if(Serial) Serial.println("FATAL task/queue allocation; reboot"); delay(1000); }
  }
  if(configRequested&&xTaskCreate(webWorker,"web-config",12288,nullptr,1,nullptr)!=pdPASS)
    say("ERR web task allocation; serial configuration still available");
  say(configRequested?"Configuration mode: Wi-Fi enabled for up to 5 idle minutes.":"Normal mode: Wi-Fi OFF. Hold K1+K3 on next boot for web configuration.");
  say("S3 MacroPad v2.2 ready. TRACE ON. HELP for commands. USB + BLE output. MODE to select.");
}
void loop() {
  // HTTP transport never runs in this task. Only a brief configuration transaction
  // (including a deliberate SAVE) can hold this mutex, not a slow network client.
  xSemaphoreTake(configMutex,portMAX_DELAY);
  scanButtons(millis()); scanEncoder(); serviceSerial();
  xSemaphoreGive(configMutex);
  delay(1);
}
