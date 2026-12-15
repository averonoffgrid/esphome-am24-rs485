#pragma once
#include "esphome/core/component.h"
#include "esphome/core/hal.h"
#include "esphome/components/uart/uart.h"
#include <driver/gpio.h>
#include <cstdint>
#include <cmath>
class AM24 : public esphome::Component {
 public:
  void setup() override {
    gpio_set_level(GPIO_NUM_10, 0);
    gpio_set_direction(GPIO_NUM_10, GPIO_MODE_OUTPUT);
    gpio_set_pull_mode(GPIO_NUM_20, GPIO_PULLUP_ONLY);
  }
  float get_setup_priority() const override { return esphome::setup_priority::DATA; }
  uint32_t raw_rx_bytes=0;
  uint8_t address=0, flags=0, voltage=0, current=0, speed=0, jog=0, sensitivity=0, rebound=0, config_flags=0;
  uint16_t channel=0;
  int position=0, direction=0;
  bool running=false, seen=false, changed=false, config_changed=false;
  uint32_t last=0, latency=0, tx=0, rx=0, errors=0, timeouts=0;
  bool online() const { return seen && uint32_t(esphome::millis()-last)<3000; }
  void send(esphome::uart::UARTComponent &u,uint8_t a,uint16_t c,uint8_t t,uint8_t v) {
    uint8_t f[]={0x9a,a,uint8_t(c),uint8_t(c>>8),t,v,0};
    for(int i=1;i<6;i++) f[6]^=f[i];
    gpio_set_level(GPIO_NUM_10, 1);
    esphome::delayMicroseconds(20);
    u.write_array(f,7);
    u.flush();
    gpio_set_level(GPIO_NUM_10, 0);
    ++tx;
  }
  void command(esphome::uart::UARTComponent &u,uint8_t t,uint8_t v) {
    if (!seen || (!online() && !(t==0x0a && v==0xcc))) return;
    if(t==0x0a && v!=0xcc && !(flags&2)) return;
    // Defer commands until the current inquiry finishes.
    pending=true; pt=t; pv=v;
  }
  void target(esphome::uart::UARTComponent &u,float p,bool invert) {
    if(!online() || !(flags&2) || !std::isfinite(p)) return;
    int n=std::lround(p*100); if(n<0)n=0; if(n>100)n=100;
    command(u,0xdd,invert?100-n:n);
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
      if(seen && (buf[1]!=address || c!=channel))continue;
      if(buf[7]==0xcb && waiting==2) {
        jog=buf[4]; sensitivity=buf[5]; rebound=buf[6]; config_flags=buf[8];
        config_changed=true; waiting=0; ++rx; continue;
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
    if(pending){
      pending=false;
      if(online() || (pt==0x0a && pv==0xcc))send(u,address,channel,pt,pv);
      return;
    }
    if(now-poll>=1000){
      poll=now; send(u,seen?address:0,seen?channel:0,0xcc,seen?0:0xcc); sent=esphome::millis(); waiting=1;
    } else if(online() && now-poll>400 && now-config_poll>=60000){
      config_poll=now; send(u,0,0,0xcb,0xcb); sent=esphome::millis(); waiting=2;
    }
  }
 private:
  uint8_t buf[10]{}, nbuf=0, waiting=0, pt=0,pv=0;
  uint32_t byte_time=0,sent=0,poll=0,config_poll=0;
  bool pending=false;
};
