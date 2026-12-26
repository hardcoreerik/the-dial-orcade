#include "knob_controls.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>
#define ENC_A 7
#define ENC_B 6
#define TOUCH_INT 8
#define STABLE_US 1500
#define REFRACTORY_US 6000
#define BLANK_US 3000
static volatile int32_t s_total; static int32_t s_last_poll;
static volatile uint32_t s_last_det_us; static volatile float s_vel;
static int s_level[2]={1,1}; static int s_cand[2]={1,1}; static uint32_t s_cand_us[2];
static uint32_t s_last_emit_pin[2]; static uint32_t s_last_emit_any;
static void emit(int pin,uint32_t now){
  if(now-s_last_emit_pin[pin]<REFRACTORY_US) return;
  if(now-s_last_emit_any<BLANK_US) return;
  s_last_emit_pin[pin]=now; s_last_emit_any=now;
  int dir = pin==0?1:-1; s_total+=dir;
  if(s_last_det_us){ float dt=(now-s_last_det_us)/1e6f; if(dt>0.002f&&dt<0.5f) s_vel=0.6f*s_vel+0.4f*(dir/dt); }
  s_last_det_us=now;
}
static void enc_task(void*arg){
  (void)arg;
  while(1){
    uint32_t now=(uint32_t)esp_timer_get_time();
    int lv[2]={gpio_get_level(ENC_A),gpio_get_level(ENC_B)};
    for(int p=0;p<2;p++){
      if(lv[p]!=s_cand[p]){s_cand[p]=lv[p];s_cand_us[p]=now;}
      else if(lv[p]!=s_level[p] && now-s_cand_us[p]>=STABLE_US){
        s_level[p]=lv[p]; if(lv[p]==0) emit(p,now);
      }
    }
    if(now-s_last_det_us>300000) s_vel*=0.9f;
    vTaskDelay(pdMS_TO_TICKS(1));
  }
}
void kc_encoder_init(void){
  gpio_config_t c={.pin_bit_mask=(1ULL<<ENC_A)|(1ULL<<ENC_B),.mode=GPIO_MODE_INPUT,.pull_up_en=GPIO_PULLUP_ENABLE,.pull_down_en=GPIO_PULLDOWN_DISABLE,.intr_type=GPIO_INTR_DISABLE};
  gpio_config(&c); s_level[0]=s_cand[0]=gpio_get_level(ENC_A); s_level[1]=s_cand[1]=gpio_get_level(ENC_B);
  xTaskCreatePinnedToCore(enc_task,"kc_enc",2048,NULL,10,NULL,1);
}
int kc_encoder_poll(float*vel){ int32_t t=s_total; int d=t-s_last_poll; s_last_poll=t; if(vel)*vel=s_vel; return d; }
int32_t kc_encoder_total(void){return s_total;}
uint32_t kc_encoder_rate(void){ float v=s_vel; return v<0?(uint32_t)(-v):(uint32_t)v; }
// Touch
static i2c_master_dev_handle_t s_touch; static volatile uint32_t s_int_edges; static volatile uint32_t s_int_us;
static int s_tx,s_ty; static uint32_t s_last_down_us; static bool s_down;
static void IRAM_ATTR touch_isr(void*arg){(void)arg;s_int_edges++;s_int_us=(uint32_t)esp_timer_get_time();}
static void tw(uint8_t reg,uint8_t val){ if(!s_touch)return; uint8_t b[2]={reg,val}; i2c_master_transmit(s_touch,b,2,50); }
void kc_touch_init(i2c_master_bus_handle_t bus){
  if(bus && !s_touch){ i2c_device_config_t d={.dev_addr_length=I2C_ADDR_BIT_LEN_7,.device_address=0x15,.scl_speed_hz=400000}; i2c_master_bus_add_device(bus,&d,&s_touch); }
  tw(0xFE,0x01); tw(0xFA,0x70); tw(0xEC,0x07);
  gpio_config_t c={.pin_bit_mask=1ULL<<TOUCH_INT,.mode=GPIO_MODE_INPUT,.pull_up_en=GPIO_PULLUP_ENABLE,.intr_type=GPIO_INTR_NEGEDGE};
  gpio_config(&c); gpio_install_isr_service(0); gpio_isr_handler_add(TOUCH_INT,touch_isr,NULL);
}
bool kc_touch_poll(int*x,int*y){
  uint32_t now=(uint32_t)esp_timer_get_time();
  // read when INT low or every poll (apps poll per frame; INT flag catches between-frame taps via latch below)
  if(s_touch && (gpio_get_level(TOUCH_INT)==0 || now-s_int_us<20000)){
    uint8_t reg=0x01,buf[6]={0};
    if(i2c_master_transmit_receive(s_touch,&reg,1,buf,6,20)==ESP_OK && buf[1]>0){
      s_tx=((buf[2]&0x0F)<<8)|buf[3]; s_ty=((buf[4]&0x0F)<<8)|buf[5]; s_down=true; s_last_down_us=now;
    } else if(now-s_last_down_us>100000) s_down=false;
  } else if(now-s_last_down_us>100000) s_down=false;
  if(x) *x=s_tx;
  if(y) *y=s_ty;
  return s_down;
}
uint32_t kc_touch_int_edges(void){return s_int_edges;}
