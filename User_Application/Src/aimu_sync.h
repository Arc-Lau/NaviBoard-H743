#pragma once
#include <stdint.h>
#include <math.h>
#include <string.h>

// 0x202, 0x206, 0x207 echo a complete chassis epoch. 0x208 carries its
// low word. Slots expire on local time, including across a low-word wrap.
typedef struct {
    uint32_t stamp,rx;
    float wheel,enc,imu;
    int16_t speed,temp;
    uint8_t mask,seq,status;
} AimuSlot;
typedef struct {
    AimuSlot slots[8],sample;
    float heading,x,y;
    uint8_t seen,valid,xy,segment;
} AimuSync;
static AimuSync sync4;

static float wrap4(float a){
    if(a>180 || a< -180)a=fmodf(a,360);
    if(a>180)a-=360;
    if(a< -180)a+=360;
    return a;
}
static void AimuReceive(uint32_t id,const uint8_t *b,uint32_t now){
    uint32_t stamp=0;
    memcpy(&stamp,b+4,id==0x208?2:4);
    AimuSlot *p=&sync4.slots[(stamp>>1)&7];
    if(!p->mask || now-p->rx>=10 || (uint16_t)p->stamp!=(uint16_t)stamp ||
       (id!=0x208 && (p->mask&7) && stamp!=p->stamp)){
        *p=(AimuSlot){.stamp=stamp,.rx=now};
    }
    if(id!=0x208)p->stamp=stamp;
    switch(id){
    case 0x202:memcpy(&p->wheel,b,4);p->mask|=1;break;
    case 0x206:memcpy(&p->enc,b,4);p->mask|=2;break;
    case 0x207:memcpy(&p->imu,b,4);p->mask|=4;break;
    case 0x208:
        memcpy(&p->speed,b,2);memcpy(&p->temp,b+2,2);
        p->status=b[6];p->seq=b[7];p->mask|=8;break;
    }
    if((p->mask&13)!=13)return;
    AimuSlot *q=&sync4.sample;
    uint32_t delta=p->stamp-q->stamp;
    if(sync4.seen && now-q->rx<12 && (!delta || delta>0x7fffffffU))return;
    if((p->status&3)!=3 || !(p->mask&2)){
        if((p->status&3)==3 && !(p->mask&2))return; // Wait for the matching encoder.
        sync4.valid=sync4.xy=0;
    }else{
        float da=wrap4(p->imu-q->imu)-(p->enc-q->enc);
        int velocity_ok=navigation_can.state_valid && now-navigation_can.state_rx_ms<=4;
        if(!sync4.valid || delta>10 || now-q->rx>=10 || fabsf(da)>4.f+2.f*delta){
            // Start a new independent comparison segment in the display convention.
            sync4.heading=-p->wheel;
            sync4.x=sync4.y=0;
            sync4.segment++;
            sync4.xy=velocity_ok;
        }else{
            float mid=(sync4.heading+.5f*da)*.01745329252f;
            sync4.heading=wrap4(sync4.heading+da);
            if(velocity_ok){
                if(!sync4.xy){
                    sync4.x=sync4.y=0;sync4.xy=1;sync4.segment++;
                }
                // Reflect chassis X once, as in the vehicle's default NaviStudio calibration.
                float vx=-navigation_can.state.vx_current,vy=navigation_can.state.vy_current;
                float c=cosf(mid),s=sinf(mid);
                sync4.x+=(vx*c-vy*s)*delta*.000001f;
                sync4.y+=(vx*s+vy*c)*delta*.000001f;
            }else sync4.xy=0;
        }
        sync4.valid=1;
    }
    *q=*p;sync4.seen=1;
}
static void AimuPack(uint8_t *out,uint32_t now){
    const AimuSlot *p=&sync4.sample;
    memset(out,0,34);
    out[32]=255;out[33]=sync4.segment;
    if(!sync4.seen || now-p->rx>=10)return;
    out[0]=(p->status&3)|(sync4.valid?4:0)|(sync4.xy?8:0);
    out[1]=p->seq;memcpy(out+2,&p->temp,2);
    memcpy(out+4,&p->imu,4);
    float rate=p->speed*.1f;
    memcpy(out+8,&rate,4);
    memcpy(out+20,&p->stamp,4);
    out[32]=(uint8_t)(now-p->rx);
    if(sync4.valid){
        memcpy(out+12,&p->enc,4);memcpy(out+16,&sync4.heading,4);
        if(sync4.xy){memcpy(out+24,&sync4.x,4);memcpy(out+28,&sync4.y,4);}
    }
}
