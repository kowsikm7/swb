#include <stdio.h>
#include <stdlib.h>
#include "platform_api_common.h"
#include "platform_headers.h"
//#include "string.h"
//#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
//#include <unistd.h>
#include  "chrg_sts_drv.h"
//#include "adxl345.h"
#include "custom_os_queue.h"
#include "dimmer_drv.h"
#include "event_list.h"
#include "custom_os_timer.h"
#include "custom_os_memory.h"
#include "btry_mon_drv.h"
#include "nvm_common.h"
#include "HX711.h"

static const char *TAG = "CDRV";
extern void* btry_tmr_hndle;
extern void* low_btry_led_tmr;
controller_event_info charge_drv_events;
volatile uint32_t  chrg_pin_states;
uint8_t charger_state=CHARGE_DISCONNECTED;
extern int  milli_v[11];
extern void* charger_intr_hlr;

void IRAM_ATTR stdby_chrg_intr_hdlr(void *arg)
{
#if 0
    chrg_pin_states = (get_stdby_value() << CHARGER_CON_DISCON_STS_BIT)|(get_chrge_value() << CHARGER_COMPLETE_STS_BIT);
#endif
    BaseType_t xHigherPriorityTaskWokenByPost;
    charge_drv_events.intf_type=BATTERY_DRV;
    charge_drv_events.event = CHARGE_STS;
    charge_drv_events.pld.pld_data =chrg_pin_states;
    xHigherPriorityTaskWokenByPost = pdTRUE;
    //xQueueSendFromISR(controller_queue,&charge_drv_events,&xHigherPriorityTaskWokenByPost);
    xTimerStartFromISR(charger_intr_hlr, &xHigherPriorityTaskWokenByPost);
}


void charger_init(uint8_t  charger_pin)
{

    gpio_config_t io_conf;
    io_conf.intr_type = GPIO_PIN_INTR_ANYEDGE;
    io_conf.mode = GPIO_MODE_INPUT;
    io_conf.pin_bit_mask = (1ULL<<charger_pin);
    io_conf.pull_down_en = 0;
    io_conf.pull_up_en = 0;
    gpio_config(&io_conf);
    gpio_isr_handler_add(CHARGER_PIN,stdby_chrg_intr_hdlr,(void*)CHARGER_PIN);


}

uint8_t  get_chrge_value()
{
    //return gpio_get_level(CHARGER_PIN);
    uint8_t vbus = npm1300_vbusin_status();
    uint8_t usb_det=npm1300_usbdetect_status();
    if ((vbus >> VBUSINPRESENT) & 0x01)
    {
        ESP_LOGI(TAG, "VBUSprsnt");
        return 1;
    }
    else
    {
        return 0;
    }

}

uint8_t get_chrge_stndby_sts() 
{
    uint8_t sts=INVALID;
#if 0
    if((chrg_pin_states &(1<<0))==0 && ((chrg_pin_states &(1<<1)>>1)==1)) 
    {
        ESP_LOGI(TAG,"charger is connected and charg  not completed");
        sts=CONNECTED_NOT_COMPLETED;  
    }
    else  if((chrg_pin_states &(1<<0))==1 && (chrg_pin_states &(1<<1)>>1)==0)
    {
        ESP_LOGI(TAG,"charger is not connected and chrg is completed");
        sts=NOT_CONNECTED_COMPLETED;
    }
    else if ((chrg_pin_states &(1<<0))== 0 && (chrg_pin_states &(1<<1)>>1)==0)
    {
        ESP_LOGI(TAG,"charger is  connected and charg  is completed");
        sts=CONNECTED_COMPLETED;
    }
    else
    {
        ESP_LOGI(TAG,"no action ");
        sts= INVALID;   
    }

#endif 

#ifndef HARDWARE_SIM

    if(get_chrge_value()==CHARGE_PIN_CONNECTED)
    {

         ESP_LOGI(TAG,"chrgr is cnctd");
        sts=CONECTED;
    }
    else if(get_chrge_value()==CHARGE_PIN_NOT_CONNECTED)
    {
        ESP_LOGI(TAG,"chrgr is nt cnctd");
        sts=CHARGER_NOT_CONNECTED;
    }
    else
    {
        ESP_LOGI(TAG,"no actn");
        sts= INVALID;
    }
#else
     ESP_LOGI(TAG,"chrgr is cnctd");
    sts=CONECTED;
#endif
    return sts;
}
void charge_conn_disconn_led_actions(uint8_t chrg_pin_state_pld)
{
    ESP_LOGI(TAG,"chrgr intrp trgrd %d ",chrg_pin_state_pld);
    if(chrg_pin_state_pld == CHARGE_CONNECTED)
    {
        ESP_LOGI(TAG,"chrge pin cnctd");
        //os_timer_stop(&low_btry_led_tmr,0);
        //dimmer_red_led_off();  //here check if the red led is already on or no then off it
        uint8_t en_dis =0;
        nvm_parameter_read(NVM_DATA,NVM_EN_DIS_ALERT_NOFI,read_len_from_nvm_idf(NVM_EN_DIS_ALERT_NOFI,NVM_DATA),(uint8_t*)&en_dis);
        if (en_dis &(1<<7))
        {
            const_glow_off();
        }
        //pattern(0,255,0,CIRCULAR_PATTERN,4,1000,0);
        const_glow_on(255,255,255);
        //os_timer_stop(&btry_tmr_hndle,0);
        reset_battery_param();
        uint8_t high_batt_flg = 1;
        nvm_parameter_write(NVM_DATA,HIGH_BATT_CHG_FLG,read_len_from_nvm_idf(HIGH_BATT_CHG_FLG, NVM_DATA),(uint8_t*)&high_batt_flg);
        rtc_high_chrg=high_batt_flg;
        //nvm_commit(NVM_DATA);
    }
    else if(chrg_pin_state_pld == CHARGE_DISCONNECTED)
    {
        reset_battery_param();
        uint8_t en_dis =0;
        nvm_parameter_read(NVM_DATA,NVM_EN_DIS_ALERT_NOFI,read_len_from_nvm_idf(NVM_EN_DIS_ALERT_NOFI,NVM_DATA),(uint8_t*)&en_dis);
        if (en_dis &(1<<7))
        {
            uint32_t btl =0;
            nvm_parameter_read(NVM_DATA,NVM_BOTTLE_LED_NOT,read_len_from_nvm_idf(NVM_FRESHNESS_LED_NOT,NVM_DATA),(uint8_t*)&btl);
            if (btl != 0)
                const_glow_on(btl & 0xFF,(btl >> 8)& 0xFF, (btl >> 16)& 0xFF);
            else
                const_glow_on(255,255, 0);
        }
        os_timer_update_config(&btry_tmr_hndle,500,0);
        ESP_LOGW(TAG,"btry vlt prdic tmr strtd");

       ESP_LOGI(TAG,"chrge nt cnctd");
        //dimmer_green_led_off(); //here check if the green led is already on or no then off it
        flush_up(dimmer_queue);
       if (((en_dis &(1<<7))>>7)!=1)
       {
        dimmer_RGB_off();
       }
#if 0
        //check the sleep cycle and if there is any calculate the remaining sleep and enter the remaining sleep
        uint8_t slp_state=0;
        nvm_parameter_read(NVM_DATA,USER_CONFIG_SLP_STATE,read_len_from_nvm_idf(USER_CONFIG_SLP_STATE,NVM_DATA),(uint8_t*)&slp_state);
        if(slp_state == SLP_RCVD)
        {
            uint32_t slp_sch_end_time = 0;
            uint32_t slp_sch_srt_time = 0;

            nvm_parameter_read(NVM_DATA,NVM_USER_CONFIG_SLP_END_TIME,read_len_from_nvm_idf(NVM_USER_CONFIG_SLP_END_TIME,NVM_DATA),(uint8_t*)&slp_sch_end_time);

            nvm_parameter_read(NVM_DATA,NVM_USER_CONFIG_SLP_STRT_TIME,read_len_from_nvm_idf(NVM_USER_CONFIG_SLP_STRT_TIME,NVM_DATA),(uint8_t*)&slp_sch_srt_time);
            
            int16_t user_config_slp_pending_dur=0;
            time_t curr_time  = get_time();
            if(curr_time > slp_sch_srt_time)
            {
                if(curr_time < slp_sch_end_time)
                {
                user_config_slp_pending_dur = slp_sch_end_time-curr_time;
                esp_sleep_enable_timer_wakeup(user_config_slp_pending_dur * 1000000ULL);
                esp_sleep_enable_ext0_wakeup(drv_pin.intr_2, 1);
                esp_sleep_enable_ext1_wakeup(1ULL << CHARGER_PIN, 0);
                dimmer_RGB_off();
                esp_deep_sleep_start();
                get_wakeup_source(WAKEUP_BY_USER_CONFIG_SLEEP);
                }

            }
        }
    #endif
    }
#if 0
    else if(((chrg_pin_state_pld &(1<<CHARGER_CON_DISCON_STS_BIT))==CHARGE_PIN_CONNECTED)&&((chrg_pin_state_pld &(1<<CHARGER_COMPLETE_STS_BIT))==CHARGE_COMPLETED)&&(get_stdby_value()==CHARGE_PIN_CONNECTED)&&(get_chrge_value()==CHARGE_COMPLETED))
    {
        ESP_LOGI(TAG,"charge conctd compltd"); //now its disabeled due to interrupt issue and complete state not required
        //here we need to send the charge full/complete sts to app and have to maintain the percentage calculation also 100 on this time
    }
    //here another condition we need to check if two pins are high off the led
#endif
}



