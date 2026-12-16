#pragma once
#include "esphome/core/component.h"
#include "esphome/core/hal.h"
#include "esphome/components/uart/uart.h"
#include "esphome/components/output/binary_output.h"
#include <cstdint>
#include <cmath>
#include <driver/gpio.h>
#include <string>
class AM24 : public esphome::Component {
 public:
  esphome::output::BinaryOutput *de=nullptr;
  uint32_t raw_rx_bytes=0;
  int requested=-1;
  bool config_seen=false, config_requested=true;
  bool writes_enabled=false;
  uint32_t flush_errors=0, status_rx=0, config_rx=0, commands=0;
  std::string result="Waiting for status";
  void suspend() { pending=false; provision_address=0; waiting=0; nbuf=0; seen=false; config_seen=false; requested=-1; config_requested=true; result="Polling disabled"; }
  bool addressed() const { return seen && address>=1 && address<=99 && channel!=0; }
  bool disable_pullup() { return gpio_pullup_dis(GPIO_NUM_20)==ESP_OK; }
  uint8_t address=0, flags=0, voltage=0, current=0, speed=0, jog=0, sensitivity=0, rebound=0, config_flags=0;
  uint16_t channel=0;
  int position=0, direction=0;
  bool running=false, seen=false, changed=false, config_changed=false;
  uint32_t last=0, latency=0, tx=0, rx=0, errors=0, timeouts=0;
  bool online() const { return seen && uint32_t(esphome::millis()-last)<3000; }
  void send(esphome::uart::UARTComponent &u,uint8_t a,uint16_t c,uint8_t t,uint8_t v) {
    uint8_t f[]={0x9a,a,uint8_t(c),uint8_t(c>>8),t,v,0};
    for(int i=1;i<6;i++) f[6]^=f[i];
    if (!de) return;
    de->turn_on();
    esphome::delayMicroseconds(20);
    u.write_array(f,7);
    auto result=u.flush();
    if(result!=esphome::uart::UARTFlushResult::UART_FLUSH_RESULT_SUCCESS) ++flush_errors;
    de->turn_off();
    ++tx;
  }
  void command(esphome::uart::UARTComponent &u,uint8_t t,uint8_t v) {
    if (!addressed() || (!online() && !(t==0x0a && v==0xcc))) { result="Rejected: no valid motor address or status"; return; }
    if(pending && pt==0x0a && pv==0xcc && !(t==0x0a && v==0xcc)) return;
    if(t==0x0a && v>=1 && v<=4 && !(flags & (1u<<(v+1)))) { result="Rejected: middle limit not configured"; return; }
    if(t!=0x0a && t!=0xdd && !writes_enabled) return;
    if(t==0x0a && v!=0xcc && v!=0x0d && v!=0x0e && v!=0xaa && v!=0xa6 && !(flags&2)) { result="Rejected: limits not configured"; return; }
    if(t==0x0a && (v==0xaa || v==0xa6) && !writes_enabled) return;
    if(t==0x0a) requested=-1;
    if(t==0x0a && v==0xcc) provision_address=0;
    result="Command queued";
    // Defer commands until the current inquiry finishes.
    pending=true; pt=t; pv=v;
  }
  void target(esphome::uart::UARTComponent &u,float p,bool invert) {
    if(!addressed() || !online() || !(flags&2) || !std::isfinite(p)) { result="Rejected: position unavailable or limits not configured"; return; }
    if(pending && pt==0x0a && pv==0xcc) return;
    int n=std::lround(p*100); if(n<0)n=0; if(n>100)n=100;
    requested=n; command(u,0xdd,invert?100-n:n);
  }
  void tick(esphome::uart::UARTComponent &u,bool invert) {
    uint32_t now=esphome::millis();
    if(nbuf && now-byte_time>100) nbuf=0;
    uint8_t b;
    while(u.available() && u.read_byte(&b)) {
      ++raw_rx_bytes;
      byte_time=esphome::millis();
      if(!nbuf && b!=0xd8) continue;
      buf[nbuf++]=b;
      if(nbuf!=10) continue;
      uint8_t x=0; for(int i=1;i<9;i++)x^=buf[i];
      if(x!=buf[9]) {
        ++errors;
        int k=1; while(k<10 && buf[k]!=0xd8)++k;
        nbuf=10-k; for(int j=0;j<nbuf;j++)buf[j]=buf[j+k];
        continue;
      }
      nbuf=0;
      uint16_t c=buf[2]|(uint16_t(buf[3])<<8);
      if(addressed() && (buf[1]!=address || c!=channel))continue;
      if(buf[7]==0xcb && waiting==2) {
        jog=buf[4]; sensitivity=buf[5]; rebound=buf[6]; config_flags=buf[8];
        config_seen=true; config_changed=true; waiting=0; ++rx; ++status_rx; ++config_rx; continue;
      }
      if(waiting!=1 || buf[7]>100)continue;
      int p=invert?100-buf[7]:buf[7];
      running=buf[8]&1;
      if(!running)direction=0;
      else if(seen && p!=position)direction=p>position?1:-1;
      position=p; address=buf[1]; channel=c; current=buf[4]; voltage=buf[5]; speed=buf[6]; flags=buf[8];
      seen=true; last=esphome::millis(); latency=last-sent; changed=true; waiting=0; ++rx;
    }
    now=esphome::millis();
    if(waiting && now-sent>=300){waiting=0;++timeouts;}
    if(waiting)return;
    if(provision_address && !(pending && pt==0x0a && pv==0xcc)){
      if(writes_enabled && online() && !running){
        send(u,provision_address,provision_channel,0xaa,0xaa);
        seen=false; config_seen=false; requested=-1;
      }
      provision_address=0; return;
    }
    if(pending){
      pending=false;
      if((online() || (pt==0x0a && pv==0xcc)) && ((pt==0x0a || pt==0xdd) || (writes_enabled && !running))) {
        bool global=pt==0xd2 || pt==0xd6 || pt==0xd7 || pt==0xd8 || pt==0xd9;
        if ((pt==0xdd || (pt==0x0a && (pv==0xdd || pv==0xee || (pv>=1 && pv<=4)))) && !(flags&2)) { result="Rejected: limits not configured"; return; }
        send(u,global?0:address,global?0:channel,pt,pv);
        ++commands; result="Command sent; no protocol ACK";
        if(global) config_requested=true;
      }
      return;
    }
    if(now-poll>=1000){
      poll=now; send(u,addressed()?address:0,addressed()?channel:0,0xcc,addressed()?0:0xcc); sent=esphome::millis(); waiting=1;
    } else if(online() && now-poll>400 && (config_requested || now-config_poll>=60000)){
      config_requested=false; config_poll=now; send(u,0,0,0xcb,0xcb); sent=esphome::millis(); waiting=2;
    }
  }
 private:
  uint8_t buf[10]{}, nbuf=0, waiting=0, pt=0,pv=0;
  uint32_t byte_time=0,sent=0,poll=0,config_poll=0;
  bool pending=false;
  uint8_t provision_address=0;
  uint16_t provision_channel=0;
 public:
  void provision(uint8_t a, uint16_t c) {
    if (!writes_enabled || !online() || running || a<1 || a>99 || !c) return;
    if(pending && pt==0x0a && pv==0xcc) return;
    provision_address=a; provision_channel=c;
  }
};
