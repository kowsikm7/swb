#ifdef SWB_MODE
#include <stdio.h>
#include <unistd.h>
#include <string.h>
#include <stdlib.h>
#include <time.h>
#include "platform_api_common.h"
#include "platform_headers.h"
#include "os_config.h"
#include "ble_compatibility_test.h"
#include "ble_conn_estab.h"
#include "Https_ota.h"
#include "iinv_log.h"
#include "custom_os_memory.h"
#include "custom_os_timer.h"
#include "custom_os_thread.h"
#include "custom_os_queue.h"

#include "msg_grup_stru.h"
#include "msg_enc_dec.h"
#include "msg_ste_hdlr.h"
#include "alrm_sch_cfg.h"
#include "sntp_sync_time.h"
#include "pair_conn.h"
#include "event_list.h"
#include "nvm_common.h"
#include "offline_handling.h"
#include "adxl345.h"
#include "HX711.h"
#include "swb_ste_hdlr.h"
#include "btry_mon_drv.h"
//#include "i2c_drv.h"
#include "chrg_sts_drv.h"
#include "alrm_sch_cfg.h"
#include "skt_led_common.h"
#include "i2c_drv_common.h"
#include "i2c_buf.h"
//#include "swb_ste_hdl_noti.h"
#include "dimmer_drv.h"
#include "soc/rtc.h"
#include "esp32/rtc.h"
#include "esp_sleep.h"
#include "esp32/clk.h"
#include "esp_timer.h"

double freq;
extern uint16_t ble_stop_start_cnt;
extern uint32_t msg_log_cnt;
//static const char* TAG_PRNT_CNT = "PCNT";
static const char* TAG_SWB = "SWB";
void *and_int_hdlr=NULL;
// timers
void*trv_tmr_hndl=NULL;
void*read_timer_hndl=NULL;
void* rmndr_tmr_hndl =NULL;
void* snze_tmr_hndl=NULL;
void* max_cons_tmr_hndl=NULL;
void* fresh_nes_tmr_hndle=NULL;
void* inactive_tmr_hndle=NULL;
void* sleep_hndl=NULL;
void* msrmt_timer_hndl=NULL;
void* btry_tmr_hndle=NULL;
void* data_rcv_check_tmr_hndle=NULL;
void* idle_tmr_timeout_hndle=NULL;
void* low_btry_led_tmr = NULL;
void* connectivity_on_state_tmr = NULL;
void* pattern_one_handle = NULL;
void* deep_sleep_nf_handle = NULL;
void* sleep_state_handle=NULL;
void* charge_tmr_hlr = NULL;
extern void *ping_msg_tmr;
void* adxl_fsm_tmr_hlr = NULL;
void* inact_error_tmr = NULL;
void* charger_intr_hlr = NULL;
void* fresh_start_tmr_hlr = NULL;
void* ping_msg_tmr =NULL;
extern uint8_t charger_state;
extern volatile uint8_t wdt_rst_check_flag;
extern time_t reboot_sys_time;
extern uint8_t pairing_mode_enable;
extern int adxl_curr_state;
extern float CF_FACTOR;
extern void* cont_periodic_dta_snd_tmr_hdle; // periodic handler added 
swb_states swb_curr_state = CONTAINER_PWR_OFF_STATE;       
communication_fsm_state comucatn_fsm_state = CONECTIVITY_OFF_STATE;
void stnd_by_state_hdlr(controller_event_info*);
void idle_state_hdlr(controller_event_info*);
void usg_state_hdlr(controller_event_info*);
void measuring_state_hdlr(controller_event_info*);
void pwr_off_state_hdlr(controller_event_info*);
void cal_state_hdlr(controller_event_info*);
void no_bottle_state_hdlr(controller_event_info*);
void invalid_state_hdlr(controller_event_info*);
//void (*swb_ste_hdlr_func[4])(controller_event_info*) = {stnd_by_state_hdlr,idle_state_hdlr,usg_state_hdlr,measuring_state_hdlr};
void (*swb_ste_hdlr_func[7])(controller_event_info*) = {pwr_off_state_hdlr,cal_state_hdlr,idle_state_hdlr,usg_state_hdlr,measuring_state_hdlr,no_bottle_state_hdlr,invalid_state_hdlr};

extern void (*ldcl_func[7])(event status);
extern ldcl_states ldcl_cur_ste  ;
// RGB LED CONFIG 
usr_led_config remainder_not,battery,container,freshness,battery_low,error_det,bottle_led,snz;
volatile uint64_t remainder_led_not;
volatile uint64_t container_led_not;
volatile uint64_t battery_led_not;
volatile uint64_t freshness_led_not;
volatile uint64_t battery_low_led_not;
volatile uint64_t error_detect_led_not;
volatile uint32_t bottle_led_not;
volatile uint64_t snz_led_not;
uint8_t valid_drink_time=0; swb_driver_pins drv_pin;
#if 0
uint8_t pd_sck = 25;    // Power Down and Serial Clock Input Pin
uint8_t dout = 36;      // Serial Data Output Pin
uint8_t bse_pin = 19;   // Serial Data Output Pin
uint8_t standby_pin =13;
uint8_t charger_pin=27;
#endif


unsigned long offset = 8665289; // used for tare weight 80809508744733
//static float scale = 1; // used to return weight in grams, kg, ounces, whatever
//static int16_t curr_volume=0; //Need to change the variable size : TBD
//static int16_t pre_volume=0; //Need to change the variable size : TBD
static uint32_t  curr_volume=0; //Need to change the variable size : TBD
static uint32_t  pre_volume=0; //Need to change the variable size : TBD
static uint32_t cons_wtr_vol=0;
static int16_t last_cons_dur = 0;
//static uint8_t  recal_cal_ste=0;
static uint8_t recal_sts_flag = 0;
//static float  final_offset;
uint8_t led_timer_ste = 0;
static time_t consum_strt_time;
static time_t consum_stop_time;
static time_t user_consumption_time;
uint8_t dev_in_sleep_mode=0;
uint8_t red_led_state = RED_LED_OFF;
uint8_t factory_reset_flg;
uint8_t deep_slp_entered;
uint8_t slp_state;
uint32_t slp_sch_strt_time;
uint32_t slp_sch_end_time;
uint8_t shut_down_entered;
uint8_t cnct_cnt=0;
extern uint8_t inactivity_error_metric_cnt;
extern uint8_t error_flg;
uint32_t prod_rdy_lc_1=0;
uint32_t real_tick;
uint32_t global;
uint8_t first_time_msu_flag;
uint32_t rtc_cal;
//structure dclr
transint tran;
set_con_periodic_param prdic_param;
s_con_recal_req s_recal_req;
s_con_periodic prev_reading;
notfy_flag flag;
s_conses_data cont_ses_data;
con_sts_param sts_prm;
user_param_config usr_prms_rec;
s_recal_query recal_query;
//s_con_recal_resp con_recal_resp;
//enble_disble_flg en_dis_flg;
uint8_t slp_rcv_actn_done;
RTC_DATA_ATTR uint8_t rtc_high_chrg=0;
RTC_DATA_ATTR uint8_t rtc_no_bt=0;
RTC_DATA_ATTR uint8_t rtc_us_slp=0;
RTC_DATA_ATTR uint8_t rtc_trv_slp=0;
RTC_DATA_ATTR uint8_t rtc_us_tmr=0;
RTC_DATA_ATTR uint8_t rtc_us_slp_wk =0;
RTC_DATA_ATTR uint8_t rtc_ptrn_slp_wk=0;
RTC_DATA_ATTR time_t rtc_usg_remdr_strt_time=0;
RTC_DATA_ATTR time_t rtc_usg_remdr_end_time=0;
RTC_DATA_ATTR uint8_t rtc_us_cnfg_slp_state =0;
RTC_DATA_ATTR time_t rtc_us_cnfg_slp_strt_time=0;
RTC_DATA_ATTR time_t rtc_us_cnfg_slp_end_time=0;
RTC_DATA_ATTR time_t rtc_cnsmptn_strt_time=0;
RTC_DATA_ATTR time_t rtc_cnsmptn_stp_time =0;
RTC_DATA_ATTR time_t rtc_snz_strt_time=0;
RTC_DATA_ATTR time_t rtc_snz_end_time=0;
RTC_DATA_ATTR time_t rtc_frsh_strt_time=0;
RTC_DATA_ATTR time_t rtc_frsh_end_time=0;
RTC_DATA_ATTR uint8_t rtc_frsh_exp=0;
RTC_DATA_ATTR uint16_t rem_dur=0;
RTC_DATA_ATTR time_t prv_time;
RTC_DATA_ATTR uint32_t prev_tick;
RTC_DATA_ATTR time_t real_time;
RTC_DATA_ATTR uint8_t rtc_mrgng_reg=0;
RTC_DATA_ATTR uint8_t rtc_dp_slp=0;
RTC_DATA_ATTR uint8_t rtc_tmr_wk=0;
RTC_DATA_ATTR uint8_t rtc_ext_1=0;
RTC_DATA_ATTR uint8_t rtc_slp_flg=0;
RTC_DATA_ATTR uint32_t rtc_swb_ntfy=0;
RTC_DATA_ATTR time_t rtc_us_cnsmptn_time =0;
RTC_DATA_ATTR time_t ticks_bfr= 0;  // preserved across sleep
RTC_DATA_ATTR time_t ticks_aftr= 0;        // preserved epoch time
RTC_DATA_ATTR time_t in_bfr =0;
RTC_DATA_ATTR time_t in_afr =0;

void IRAM_ATTR and_gpio_hd(void *arg)
{
    BaseType_t xHigherPriorityTaskWokenByPost;
    xHigherPriorityTaskWokenByPost = pdTRUE;
    xTimerStartFromISR(and_int_hdlr, &xHigherPriorityTaskWokenByPost);
   
    //xQueueSendFromISR(controller_queue,&controller_events,&xHigherPriorityTaskWokenByPost);
}

void and_gpio_config(uint8_t and_pin)
{
    gpio_config_t io_conf;
    io_conf.intr_type = GPIO_PIN_INTR_ANYEDGE;
    io_conf.mode = GPIO_MODE_INPUT;
    io_conf.pin_bit_mask = (1ULL<<and_pin);
    io_conf.pull_down_en = 0;
    io_conf.pull_up_en = 1;
    gpio_config(&io_conf);
    gpio_isr_handler_add(AND_PIN,and_gpio_hd,(void*)AND_PIN);
}
//callbck timer
void data_rcv_check_tmr_exp_cb()
{
    time_t slp_dur_srt_time_check=get_time();
    time_t slp_durr_end_time_check=0;
    //nvm_parameter_write(NVM_DATA,NVM_SLP_STRT_TIME,read_len_from_nvm_idf(NVM_SLP_STRT_TIME),(uint8_t*)&slp_dur_srt_time_check);
    nvm_parameter_read(NVM_DATA,NVM_SLP_END_TIME,read_len_from_nvm_idf(NVM_SLP_END_TIME, NVM_DATA),(uint8_t*)&slp_durr_end_time_check);
    time_t remain_sleep_dur=(slp_durr_end_time_check-slp_dur_srt_time_check);
    if(remain_sleep_dur!=0)
    {
        time_t curr_time=get_time();
        if(curr_time >  slp_durr_end_time_check)
        {
            ESP_LOGW(TAG_SWB,"nact_slp ");
        }
        else if(curr_time < slp_durr_end_time_check)
        {
            //uint64_t value =(remain_sleep_dur*1000000);
            //uint64_t value =(usr_prms_rec.inactive_dur*MIN_TO_SEC)*1000000;
            uint8_t ret = esp_sleep_enable_timer_wakeup(remain_sleep_dur*1000000ULL);
            dimmer_RGB_off();
            if(ret==ESP_OK)
            {
                ESP_LOGW(TAG_SWB,"slp_ret_suc%d",ret);
            }
            prev_tick = esp_rtc_get_time_us()/1000;
            prv_time = get_time();
            ESP_LOGI(TAG_SWB,"esp_tmr_prv %ld",prv_time);
            esp_sleep_enable_ext1_wakeup(1ULL<<AND_PIN,0);
            hibernate();
        }

    }
    else
    {
        ESP_LOGW(TAG_SWB,"slprmtmrntext");
    }
    //get_wakeup_source();  // currently this not in use hence this wakeup source comanded 
}
void color_patrn_confg()
{
    nvm_parameter_read(NVM_DATA,NVM_REMAINDER_LED_NOT,read_len_from_nvm_idf(NVM_REMAINDER_LED_NOT,NVM_DATA),(uint8_t*)&remainder_led_not);
#if 0
    remainder_not.pattern = (((remainder_led_not>>24)&0x04) == 0x04) ? BREATHE_PATTERN : CIRCULAR_PATTERN;
    switch ((remainder_led_not>>24)& 0x03) {
        case 0x01:
            remainder_not.time = SLOW_MS;
            break;
        case 0x02:
            remainder_not.time = MEDIUM_MS;
            break;
        case 0x03:
            remainder_not.time = FAST_MS;
            break;
    }
     ESP_LOGI(TAG_SWB,"rmdld %d ",remainder_led_not);
    ESP_LOGI(TAG_SWB,"rmdrp %d t %d ",remainder_not.pattern,remainder_not.time);
#endif

    nvm_parameter_read(NVM_DATA,NVM_BATTERY_LED_NOT,read_len_from_nvm_idf(NVM_BATTERY_LED_NOT,NVM_DATA),(uint8_t*)&battery_led_not);
#if 0
    battery.pattern = (((battery_led_not>>24)&0x04) == 0x04) ? BREATHE_PATTERN : CIRCULAR_PATTERN;
    switch ((battery_led_not>>24)& 0x03) {
        case 0x01:
            battery.time = SLOW_MS;
            break;
        case 0x02:
            battery.time = MEDIUM_MS;
            break;
        case 0x03:
            battery.time = FAST_MS;
            break;
    }
#endif

    nvm_parameter_read(NVM_DATA,NVM_CONTAINER_LED_NOT,read_len_from_nvm_idf(NVM_CONTAINER_LED_NOT,NVM_DATA),(uint8_t*)&container_led_not);
#if 0
    container.pattern = (((container_led_not>>24)&0x04) == 0x04) ? BREATHE_PATTERN : CIRCULAR_PATTERN;
    switch ((container_led_not>>24)& 0x03) {
        case 0x01:
            container.time = SLOW_MS;
            break;
        case 0x02:
            container.time = MEDIUM_MS;
            break;
        case 0x03:
            container.time = FAST_MS;
            break;
    }
#endif

    nvm_parameter_read(NVM_DATA,NVM_BATTERY_LOW_LED_NOT,read_len_from_nvm_idf(NVM_BATTERY_LOW_LED_NOT,NVM_DATA),(uint8_t*)&battery_low_led_not);
#if 0
    battery_low.pattern = (((battery_low_led_not>>24)&0x04) == 0x04) ? BREATHE_PATTERN : CIRCULAR_PATTERN;
    switch ((battery_low_led_not>>24)& 0x03) {
        case 0x01:
            battery_low.time = SLOW_MS;
            break;
        case 0x02:
            battery_low.time = MEDIUM_MS;
            break;
        case 0x03:
            battery_low.time = FAST_MS;
            break;


    }
#endif

    nvm_parameter_read(NVM_DATA,NVM_SNZ_NOT,read_len_from_nvm_idf(NVM_SNZ_NOT,NVM_DATA),(uint8_t*)&snz_led_not);
#if 0
    snz.pattern = (((snz_led_not>>24)&0x04) == 0x04) ? BREATHE_PATTERN : CIRCULAR_PATTERN;
    switch ((snz_led_not>>24)& 0x03) {
        case 0x01:
            snz.time = SLOW_MS;
            break;
        case 0x02:
            snz.time = MEDIUM_MS;
            break;
        case 0x03:
            snz.time = FAST_MS;
            break;


    }
#endif
    nvm_parameter_read(NVM_DATA,NVM_FRESHNESS_LED_NOT,read_len_from_nvm_idf(NVM_FRESHNESS_LED_NOT,NVM_DATA),(uint8_t*)&freshness_led_not);
#if 0
    freshness.pattern = (((freshness_led_not>>24)&0x04) == 0x04) ? BREATHE_PATTERN : CIRCULAR_PATTERN;
    switch ((freshness_led_not>>24)& 0x03) {
        case 0x01:
            freshness.time = SLOW_MS;
            break;
        case 0x02:
            freshness.time = MEDIUM_MS;
            break;
        case 0x03:
            freshness.time = FAST_MS;
            break;
    }
#endif 


    nvm_parameter_read(NVM_DATA,NVM_ERROR_DETECT_LED_NOT,read_len_from_nvm_idf(NVM_ERROR_DETECT_LED_NOT,NVM_DATA),(uint8_t*)&error_detect_led_not);
#if 0
    error_det.pattern = (((error_detect__led_not>>24)&0x04) == 0x04) ? BREATHE_PATTERN : CIRCULAR_PATTERN;
    switch ((error_detect__led_not>>24)& 0x03) {
        case 0x01:
            error_det.time = SLOW_MS;
            break;
        case 0x02:
            error_det.time = MEDIUM_MS;
            break;
        case 0x03:
            error_det.time = FAST_MS;
            break;
    }
#endif

    nvm_parameter_read(NVM_DATA,NVM_BOTTLE_LED_NOT,read_len_from_nvm_idf(NVM_BOTTLE_LED_NOT,NVM_DATA),(uint8_t*)&bottle_led_not);
#if 0
    bottle_led.pattern = (((bottle_led_not>>24)&0x04) == 0x04) ? BREATHE_PATTERN : CIRCULAR_PATTERN;
    switch ((bottle_led_not>>24)& 0x03) {
        case 0x01:
            bottle_led.time = SLOW_MS;
            break;
        case 0x02:
            bottle_led.time = MEDIUM_MS;
            break;
        case 0x03:
            bottle_led.time = FAST_MS;
            break;
    }

#endif
}
void hibernate()
{
    printf("  -----hibernation call----\n");
#if 0
    freq = rtc_calibrate();
    ESP_LOGW(TAG_SWB,"Measured slow-clock frequency: %.1f Hz\n", freq);
    if(read_time_sync_status())
    {
    prev_tick = esp_rtc_get_time_us()/1000;
    prv_time = get_time();
     rtc_slp_flg=1;
    }
    ESP_LOGI(TAG_SWB,"esp tmr prv %ld",prv_time);
    esp_sleep_pd_config(ESP_PD_DOMAIN_RTC_PERIPH, ESP_PD_OPTION_OFF);
  // esp_sleep_pd_config(ESP_PD_DOMAIN_RTC_SLOW_MEM, ESP_PD_OPTION_OFF);
   esp_sleep_pd_config(ESP_PD_DOMAIN_RTC_FAST_MEM, ESP_PD_OPTION_OFF);
   esp_deep_sleep_start(); 
#endif
}

void slp_state_process_cb()
{
   if(charger_state != CHARGE_CONNECTED)
    {
        time_t  user_config_slp_pending_dur=0;
        if(esp_reset_reason()==ESP_RST_BROWNOUT|| esp_reset_reason() == ESP_RST_POWERON)
        {
         nvm_parameter_read(NVM_DATA,USER_CONFIG_SLP_STATE,read_len_from_nvm_idf(USER_CONFIG_SLP_STATE,NVM_DATA),(uint8_t*)&slp_state);
        nvm_parameter_read(NVM_DATA,NVM_USER_CONFIG_SLP_END_TIME,read_len_from_nvm_idf(NVM_USER_CONFIG_SLP_END_TIME,NVM_DATA),(uint8_t*)&slp_sch_end_time);
        
        }
        else
        {
        slp_state= rtc_us_cnfg_slp_state;
        slp_sch_end_time= rtc_us_cnfg_slp_end_time;
        
        }
        if(read_time_sync_status())
        {
            time_t curr_time  = get_time();

            user_config_slp_pending_dur = slp_sch_end_time-curr_time;
        }
        else
        {
            ESP_LOGI(TAG_SWB,"tm_ntsynd_slp_st_prc");
        }
        ESP_LOGW(TAG_SWB,"usrcnf_pnddr %ld",user_config_slp_pending_dur); 
        if(slp_state != NO_SLP_PROCESS)
        {
            shut_down_entered=0;
            ESP_LOGI(TAG_SWB,"slpclbck");
            //ble_stop();
            esp_sleep_enable_timer_wakeup(user_config_slp_pending_dur*1000000ULL);//thisfunction have limitations so 1000000ULL-is used
          // esp_sleep_enable_ext0_wakeup(CHARGER_PIN,0);//interrupt trigggred when pin goes to high (activity_intrp)
          
                //esp_sleep_enable_ext1_wakeup(1ULL<<drv_pin.intr_2,0);
            //interrupt trigggred when pin goes to low (charge_connect_intrp)
            esp_sleep_enable_ext1_wakeup(1ULL<<AND_PIN,0); //falling edge triggered when button pressed
            dimmer_RGB_off();
            rtc_us_slp_wk=1;
           hibernate();//enter deep sleep mode
           //esp_deep_sleep_start();
#if 0
            uint8_t rett = esp_light_sleep_start();
            ESP_LOGW(TAG_SWB,"slp_retrn %d\n",rett);
            if(rett ==  ESP_OK)
            {
                ESP_LOGW(TAG_SWB,"slp mode ent succ");
            }
#endif
            get_wakeup_source(WAKEUP_BY_USER_CONFIG_SLEEP);
        }
   }
    else
    {
        ESP_LOGI(TAG_SWB,"slp_cb_ignrd_chrg");

        ESP_LOGW(TAG_SWB," at_slp_state");
        time_t curr_time =get_time();
        if(esp_reset_reason()==ESP_RST_BROWNOUT|| esp_reset_reason() == ESP_RST_POWERON)
        {
            nvm_parameter_read(NVM_DATA,USER_CONFIG_SLP_STATE,read_len_from_nvm_idf(USER_CONFIG_SLP_STATE,NVM_DATA),(uint8_t*)&slp_state);
            nvm_parameter_read(NVM_DATA,NVM_USER_CONFIG_SLP_END_TIME,read_len_from_nvm_idf(NVM_USER_CONFIG_SLP_END_TIME,NVM_DATA),(uint8_t*)&slp_sch_end_time);

        }
        else
        {
            slp_state= rtc_us_cnfg_slp_state;
            slp_sch_end_time= rtc_us_cnfg_slp_end_time;

        }
        if(read_time_sync_status())
        {
            time_t curr_time  = get_time();
            time_t remain_sleep_dur=(slp_sch_end_time-curr_time);

        }
        else
        {
            ESP_LOGI(TAG_SWB,"tm_ntsynd_slp_st_prc");
        }


        time_t remain_sleep_dur=(slp_sch_end_time-curr_time);
        if(slp_state != NO_SLP_PROCESS)
        {
        if(remain_sleep_dur!=0 && remain_sleep_dur > 0)
        {
            //pattern(0,255,0,CIRCULAR_PATTERN,3,65,0);
            uint8_t ret = esp_sleep_enable_timer_wakeup(remain_sleep_dur*1000000ULL);
          //  esp_sleep_enable_ext0_wakeup(BUTTON_PIN,0); //interrupt trigggred when goes to high
            //esp_sleep_enable_ext1_wakeup((1ULL<<drv_pin.intr_2),1);
            esp_sleep_enable_ext1_wakeup((1ULL<<AND_PIN),1);
            rtc_us_slp_wk=1;
            custom_os_timer_create(&fresh_start_tmr_hlr,4000,&deep_sleep_timer_callback,"frsh start deep sleep",0,1,0);

        }
        }
         get_wakeup_source(WAKEUP_BY_USER_CONFIG_SLEEP);


    }
}

void sleep_exp_tmr_exp_cb()
{
    if(charger_state == CHARGE_CONNECTED)
    {
        ESP_LOGW(TAG_SWB,"slp_exp_tmr");
        time_t curr_time =get_time();
        time_t remain_sleep_dur=(slp_sch_end_time-curr_time);
        if(remain_sleep_dur!=0 && remain_sleep_dur > 0)
        {
            //pattern(0,255,0,CIRCULAR_PATTERN,3,65,0);
            uint8_t ret = esp_sleep_enable_timer_wakeup(remain_sleep_dur*1000000ULL);
            //esp_sleep_enable_ext0_wakeup(BUTTON_PIN,0); //interrupt trigggred when goes to high
            //esp_sleep_enable_ext1_wakeup((1ULL<<drv_pin.intr_2),0);
            esp_sleep_enable_ext1_wakeup((1ULL<<AND_PIN),1);
            custom_os_timer_create(&fresh_start_tmr_hlr,4000,&deep_sleep_timer_callback,"frsh start deep sleep",0,1,0);

        }

    }

    if(charger_state != CHARGE_CONNECTED)
    {
       time_t curr_time =get_time();
        time_t remain_sleep_dur=(slp_sch_end_time-curr_time);
        if(remain_sleep_dur!=0 && remain_sleep_dur > 0)
        {
        uint8_t ret = esp_sleep_enable_timer_wakeup(remain_sleep_dur*1000000ULL);
        //esp_sleep_enable_ext0_wakeup(BUTTON_PIN,0); //interrupt trigggred when goes to high
        //esp_sleep_enable_ext1_wakeup((1ULL<<drv_pin.intr_2),0);
        esp_sleep_enable_ext1_wakeup((1ULL<<AND_PIN),0);
        dimmer_RGB_off();
        if(ret==ESP_OK)
        {
            ESP_LOGW(TAG_SWB,"slp_rt_suc_dur : %ld", remain_sleep_dur);
        }
        //esp_deep_sleep_start();
        hibernate();
        ESP_LOGW(TAG_SWB,"slp_tmr_exp");
    }
    } 
}

void idle_timeout_tmr_exp_cb()
{
    ESP_LOGW(TAG_SWB,"idl_t/o_tmr_exp");
    comucatn_fsm_state = CONECTIVITY_OFF_STATE;
    os_timer_stop(&cont_periodic_dta_snd_tmr_hdle,0);//here periodic timer stopped to handle the thread switching 
    //change the communication state as connectivity off state 
    //stop the periodic timer 
}


void non_func_btry_slp_cb()
{
    swb_curr_state=CONTAINER_PWR_OFF_STATE;
    dimmer_RGB_off();
    //nvm_parameter_read(NVM_DATA,NVM_DEEP_SLEEP_ENTERED,read_len_from_nvm_idf(NVM_DEEP_SLEEP_ENTERED,NVM_DATA),(uint8_t*)&deep_slp_entered);
    //portDISABLE_INTERRUPTS();
#if 0
    if(deep_slp_entered == 2)
    {
        esp_sleep_enable_ext0_wakeup(CHARGER_PIN,1); //rising edge triggered when charger is pulled out
    }
    else
    {
        esp_sleep_enable_ext0_wakeup(CHARGER_PIN,0); //falling edge triggered when charger is ON
    }
#endif
    esp_sleep_enable_ext1_wakeup(1ULL<<drv_pin.intr_2,0); //falling edge triggered when button pressed
    hibernate(); //enter deep sleep mode
}

void fresh_nes_tmr_exp_cb()
{
    ESP_LOGW(TAG_SWB,"frsh_tmr_exp");
    reminders_tmr_stop();
    uint8_t freshness_expired=1;
    rtc_frsh_exp=freshness_expired;
    nvm_parameter_write(NVM_DATA,NVM_FRESHNESS_EXPIRED,read_len_from_nvm_idf(NVM_FRESHNESS_EXPIRED,NVM_DATA),(uint8_t*)&freshness_expired);
    nvm_commit(NVM_DATA);
    queue_event_send(CTRLR_THREAD,FRESH_NES_TMR_EXPRY,NULL,0,IPC_THREAD_CONTEXT,PLD_NOT_PRESENT,IPC_PLD_FREE_NOT_REQ,controller_queue);
}

void snz_tmr_exp_cb()
{
    flag.snze_tmr_flag=0;
    uint8_t freshness_expired=0;
    if(esp_reset_reason()==ESP_RST_BROWNOUT|| esp_reset_reason() == ESP_RST_POWERON)
    {
     nvm_parameter_read(NVM_DATA,NVM_FRESHNESS_EXPIRED,read_len_from_nvm_idf(NVM_FRESHNESS_EXPIRED,NVM_DATA),(uint8_t*)&freshness_expired);
    
    }
    else
    {
    freshness_expired= rtc_frsh_exp;
    }
    if((usr_prms_rec.usage_remainder!=0) && ((usr_prms_rec.en_dis_alert_nofi & (1<<USG_ENDIS_BIT))>>USG_ENDIS_BIT)&&(freshness_expired!=1))
    {
        ESP_LOGW(TAG_SWB,"rmd_tm_in_snz_cb %d",usr_prms_rec.usage_remainder);
        if(slp_state !=SLP_ENTERED)
        {
            os_timer_update_config(&rmndr_tmr_hndl,usr_prms_rec.usage_remainder*MIN_TO_MILISEC,0); // update with user variable 
        }
        //os_timer_update_config(&rmndr_tmr_hndl,usr_prms_rec.usage_remainder*SEC_TO_MILLISEC,0); // update with u
        else
        {
            ESP_LOGI(TAG_SWB,"usr_slp_entrd_snz_exp");
        }
    }
#if 0
    if((((usr_prms_rec.en_dis_alert_nofi & (1<<SNOOZE_ENDIS_BIT))>>SNOOZE_ENDIS_BIT)==1))
    {
        notify_sts.post_pone_remindr=1;
        Con_notify_sts((uint8_t*)&notify_sts,CON_NOTIFY_STS,sizeof(notify_sts),0,NOTIFY,0);
        notify_sts.post_pone_remindr=0;
        if((usr_prms_rec.en_dis_alert_nofi & (1<<LED_ENDIS_BIT)))
            pattern(255,255,0,CIRCULAR_PATTERN,5,100,0); //yellow
    }
#endif

    queue_event_send(CTRLR_THREAD,SNZ_TMR_EXPRY,NULL,0,IPC_THREAD_CONTEXT,PLD_NOT_PRESENT,IPC_PLD_FREE_NOT_REQ,controller_queue);
    // as of now  we are using the reminder timer expiry for both snooze and reinder 
}

void max_cons_tmr_cb()
{
    ESP_LOGW(TAG_SWB,"mx_cn_tmr_exp");
    int tilt_angle = get_tilt_angle();
    queue_event_send(CTRLR_THREAD,MAX_CONSP_TMR_EXPRY,(void*)tilt_angle,0,IPC_THREAD_CONTEXT,PLD_NOT_PRESENT,IPC_PLD_FREE_NOT_REQ,controller_queue);
}

void rmndr_tmr_exp_cb()
{
    ESP_LOGW(TAG_SWB,"rmdr_tmr_exp");
    time_t usage_remndr_strt_time=0;
    time_t usage_remndr_end_time=0;
    uint8_t freshness_expired=0;
    if(esp_reset_reason()==ESP_RST_BROWNOUT|| esp_reset_reason() == ESP_RST_POWERON)
    {
        nvm_parameter_read(NVM_DATA,NVM_FRESHNESS_EXPIRED,read_len_from_nvm_idf(NVM_FRESHNESS_EXPIRED,NVM_DATA),(uint8_t*)&freshness_expired);
        
    }
    else
    {
        freshness_expired= rtc_frsh_exp;
    }
    if(freshness_expired!=1)
    {
    queue_event_send(CTRLR_THREAD,RMNDR_TMR_EXPRY,NULL,0,IPC_THREAD_CONTEXT,PLD_NOT_PRESENT,IPC_PLD_FREE_NOT_REQ,controller_queue);
    }
    else
    {
        ESP_LOGW(TAG_SWB,"frsh_alrdy_exp %d ",freshness_expired);
    }
    // add the UI FSM enum in controller queue
    //on remainder timer expiry  send the notification to app and update the time config and enable the remainder flag also
    ESP_LOGW(TAG_SWB,"usg_rmdr %d",usr_prms_rec.usage_remainder);
    if((usr_prms_rec.usage_remainder!=0) && ((usr_prms_rec.en_dis_alert_nofi & (1<<USG_ENDIS_BIT))>>USG_ENDIS_BIT)&&(freshness_expired!=1))
    {
        if(read_time_sync_status())
        {
            //flag.rmndr_tmr_flag =1;
            if(read_time_sync_status())
            {
            usage_remndr_strt_time=get_time();
            }
            usage_remndr_end_time=usage_remndr_strt_time+ (usr_prms_rec.usage_remainder*MIN_TO_SEC);
            //usage_remndr_end_time=usage_remndr_strt_time+ (usr_prms_rec.usage_remainder);
            nvm_parameter_write(NVM_DATA,NVM_USG_REM_STRT_TIME,read_len_from_nvm_idf(NVM_USG_REM_STRT_TIME,NVM_DATA),(uint8_t*)&usage_remndr_strt_time);
           nvm_parameter_write(NVM_DATA,NVM_USG_REM_END_TIME,read_len_from_nvm_idf(NVM_USG_REM_END_TIME,NVM_DATA),(uint8_t*)&usage_remndr_end_time);
           rtc_usg_remdr_strt_time=usage_remndr_strt_time;
           rtc_usg_remdr_end_time=usage_remndr_end_time;

            if(slp_state!=SLP_ENTERED)
            {
                os_timer_update_config(&rmndr_tmr_hndl,usr_prms_rec.usage_remainder*MIN_TO_MILISEC,0); //once timer expired again we start the timer here for maintaining the remainder notification  
                //os_timer_update_config(&rmndr_tmr_hndl,usr_prms_rec.usage_remainder*SEC_TO_MILLISEC,0); //once timer expired again we start the timer here for maintaining the remainder notification
            }
        }
        else
        {
            ESP_LOGW(TAG_SWB,"tm_nt_sync_rmdr_exp");
        }
    }
}
void msrmnt_tmr_exp_cb()
{
    ESP_LOGW(TAG_SWB,"msrmnt_tmr_exp");
    queue_event_send(CTRLR_THREAD,MEAS_TIMER_EXPIRY,NULL,0,IPC_THREAD_CONTEXT,PLD_NOT_PRESENT,IPC_PLD_FREE_NOT_REQ,controller_queue);
    ldcl_func[ldcl_cur_ste](DATA_READ_REQ);
}
void read_tmr_exp_cb ()
{
    ESP_LOGW(TAG_SWB,"rd_tmr_exp");
    ldcl_func[ldcl_cur_ste](LDCL_READ_TIMEOUT);
}
void swb_periodic_notify_cb(void* args)
{
    ESP_LOGW(TAG_SWB,"snd_per_dat_tm %ld",get_time());
    queue_event_send(CTRLR_THREAD,PRDIC_TMR_EXP,NULL,0,IPC_THREAD_CONTEXT,PLD_NOT_PRESENT,IPC_PLD_FREE_NOT_REQ,controller_queue);
}

void low_btry_led_tmr_cb(void* arg)
{
    if(!(get_chrge_value() == CHARGE_PIN_CONNECTED))
    {
        if(red_led_state == RED_LED_OFF)
        {
            dimmer_red_led_on(FULL_BRIGHTNESS); //HALF_BRIGHTNESS  we can use this half brigtness
           red_led_state =RED_LED_ON;
        }
        else if(red_led_state == RED_LED_ON)
        {
            dimmer_red_led_off();
            red_led_state =RED_LED_OFF;
        }
    }
}
void connectivity_on_state_tmr_cb(void* arg)
{
    //enable the activity interrupt as wakeup interrupt and 
    //enable the charger interrupt as wakeup interrupt
    //config the time period for 590 secs slp period - Instead of this set the timer based on remainders specific cal its change
    //change the state as connectivity off state 
    //put the device into slp mode
    comucatn_fsm_state = CONECTIVITY_OFF_STATE;
    printf("comucatn_fsm_state in connectivity_on_state_tmr  %d",comucatn_fsm_state);
    int16_t pending_snze_rem_dur  = get_snooze_remainder_dur();
    int16_t pending_usg_rem_dur = get_usg_remainder_dur();
    int16_t pending_frshns_rem_dur = get_freshness_dur();
    time_t  user_config_slp_pending_dur_1 = 0;
    int16_t val = 0;
    uint32_t diff_t =0;
    uint8_t timer_wakeup_source=WAKEUP_BY_PATTERN_SLP_TIME;
    ESP_LOGW(TAG_SWB,"pnd_frsh_rm_dur %d usg_rm_dur %d pnd_snz_rm_dur %d", pending_frshns_rem_dur,pending_usg_rem_dur,pending_snze_rem_dur);
    if(esp_reset_reason()==ESP_RST_BROWNOUT|| esp_reset_reason() == ESP_RST_POWERON)
    {
    nvm_parameter_read(NVM_DATA,NVM_USER_CONFIG_SLP_END_TIME,read_len_from_nvm_idf(NVM_USER_CONFIG_SLP_END_TIME,NVM_DATA),(uint8_t*)&slp_sch_end_time);
    
    }
    else
    {
    slp_sch_end_time = rtc_us_cnfg_slp_end_time;
    }
    if(read_time_sync_status())
    {
        time_t curr_time  = get_time();
        ESP_LOGI(TAG_SWB,"slPsch end %d",slp_sch_end_time);


        if(curr_time < slp_sch_end_time)
        {
            user_config_slp_pending_dur_1 = slp_sch_end_time-curr_time;
            ESP_LOGI(TAG_SWB,"slP pnd %ld",user_config_slp_pending_dur_1);
        }
    }
    else
    {
        ESP_LOGI(TAG_SWB,"tm_nt_syn_slp_st_prc");
    }

    if(pending_frshns_rem_dur>0 && pending_usg_rem_dur>0)
    {
        if(pending_usg_rem_dur > pending_frshns_rem_dur)
        {
            val=pending_frshns_rem_dur-5; //offset
        }
        else
        {
            val=pending_usg_rem_dur-3;
        }
    }
    else
    {
        if(pending_frshns_rem_dur>0)
        {
            val = pending_frshns_rem_dur-5;
        }
        else if(pending_usg_rem_dur>0)
        {
            val = pending_usg_rem_dur-3;
        }
    }
    if(pending_snze_rem_dur>0)
    {
        if(val > pending_snze_rem_dur)
        {
            val = pending_snze_rem_dur-3;
        }
    }

    if(val > DEFAULT_SLP_PATTERN_DUR|| val==0||val > rem_dur)
    {
        if(rtc_tmr_wk==1)
        {
            if(comucatn_fsm_state==CONECTIVITY_ON_STATE)
            {
            if(read_time_sync_status())
            {
            ticks_aftr=get_time();
            diff_t = (ticks_aftr - ticks_bfr);
            val= rem_dur - diff_t;
            }
            }
            else
            {
              ticks_bfr=0;
               val=DEFAULT_SLP_PATTERN_DUR;
            }
            rtc_tmr_wk=0;
        }
        else if(rtc_ext_1==1)
        {
            if(disconnect_flg==1)
            {
              val=DEFAULT_SLP_PATTERN_DUR;
              rem_dur=val;
              disconnect_flg=0;
            }
            else
            {
            val= rem_dur-10;
            rtc_ext_1=0;
            }
        }
        else
        {
            val=DEFAULT_SLP_PATTERN_DUR;
        }

    }
    slp_rcv_actn_done=0;
    if((slp_state == SLP_RCVD)&&((user_config_slp_pending_dur_1!=0)&&(val>user_config_slp_pending_dur_1)))
    {
        //slp_rcv_actn_done=0;
        timer_wakeup_source=SLP_RCVD_WAKEUP_BY_USER_CONFIG_SLEEP;
        val = user_config_slp_pending_dur_1-10; // if the sleep time is near need to enable those sleep

    }
    ESP_LOGW(TAG_SWB," vl %d slp_st %d  usr_cnfg_pn_dr %ld rm_dur %d df_t %d",val,slp_state,user_config_slp_pending_dur_1,rem_dur,diff_t);
    if(charger_state != CHARGE_CONNECTED)
    {
        esp_sleep_enable_timer_wakeup(val*1000000ULL);//this function have limitations so 1000000ULL-is used
        //esp_sleep_enable_ext0_wakeup(drv_pin.intr_2,1);//interrupt trigggred when pin goes to high (activity_intrp)
        //esp_sleep_enable_ext1_wakeup(1ULL<<drv_pin.stndby_gpio,0);//interrupt trigggred when pin goes to low (charge_connect_intrp)
        
            esp_sleep_enable_ext1_wakeup(1ULL<<AND_PIN,0);
   
        /*uint64_t pinmask = (1ULL << CHARGER_PIN) | (1ULL << BUTTON_PIN);
          esp_sleep_enable_ext1_wakeup(pinmask,0);*/
        
        if(timer_wakeup_source== SLP_RCVD_WAKEUP_BY_USER_CONFIG_SLEEP)
        {
            dimmer_RGB_off();
            rtc_us_slp_wk=2;
            hibernate();
            //esp_deep_sleep_start();
        }
        else
        {
            if (((usr_prms_rec.en_dis_alert_nofi & (1<<CNST_GLW_ENDIS_BIT))>>CNST_GLW_ENDIS_BIT)==1)
            {
                if (bottle_led_not != 0)
                    const_glow_on(bottle_led_not & 0xFF,(bottle_led_not >> 8)& 0xFF, (bottle_led_not >> 16)& 0xFF);
                else
                    const_glow_on(255,255, 0);
            }

            else
            {
                dimmer_RGB_off();

            }
            if(val < DEFAULT_SLP_PATTERN_DUR || val < rem_dur)
            {
                rtc_us_tmr = 1;
                rtc_tmr_wk =0;
                
            }
            else
            {
            rtc_ptrn_slp_wk=1;
            timer_wakeup_source=WAKEUP_BY_PATTERN_SLP_TIME;
            }
            hibernate();


#if 0
            uint8_t rett = esp_light_sleep_start();
            ESP_LOGW(TAG_SWB,"slp_rtrn %d\n",rett);
            if(rett ==  ESP_OK)
            {
                ESP_LOGW(TAG_SWB,"slp md ent suc");
            }
#endif
        }
    }
    else{
        esp_sleep_enable_timer_wakeup(val*1000000ULL);
        esp_sleep_enable_ext1_wakeup(1ULL<<AND_PIN,1);
        if(timer_wakeup_source== SLP_RCVD_WAKEUP_BY_USER_CONFIG_SLEEP)
        {
            dimmer_RGB_off();
            rtc_us_slp_wk=2;
            hibernate();
            //esp_deep_sleep_start();
        }
        else
        {
            if (((usr_prms_rec.en_dis_alert_nofi & (1<<CNST_GLW_ENDIS_BIT))>>CNST_GLW_ENDIS_BIT)==1)
            {
                if (bottle_led_not != 0)
                    const_glow_on(bottle_led_not & 0xFF,(bottle_led_not >> 8)& 0xFF, (bottle_led_not >> 16)& 0xFF);
                else
                    const_glow_on(255,255, 0);
            }

            else
            {
                dimmer_RGB_off();

            }
            if(val < DEFAULT_SLP_PATTERN_DUR || val < rem_dur)
            {
                rtc_us_tmr = 1;
                rtc_tmr_wk =0;

            }
            else
            {
            rtc_ptrn_slp_wk=1;
            timer_wakeup_source=WAKEUP_BY_PATTERN_SLP_TIME;
            }
            hibernate();
        }
    }

    get_wakeup_source(timer_wakeup_source);
}

void pending_user_config_sleep_process(void)
{
    time_t curr_time =get_time();
    time_t remain_sleep_dur=(slp_sch_end_time-curr_time);
    ESP_LOGW(TAG_SWB,"pnd slp cr tm %ld slp_end_tm %d  slp_strt_tm %d",curr_time,slp_sch_end_time,slp_sch_strt_time);
    if(curr_time > slp_sch_strt_time)
    {
        if(remain_sleep_dur!=0)
        {
            time_t curr_time=get_time();
            ESP_LOGW(TAG_SWB,"cr tm in cb %ld rmn slp in cb  %ld",curr_time,remain_sleep_dur);
            if(curr_time > slp_sch_end_time)
            {
                //slp_state=NO_SLP_PROCESS;
                //check the enable and disable flag and check the start time and calculate the sleep start time 
                if(slp_state!=NO_SLP_PROCESS)
                {
                    slp_state=SLP_RCVD;
                    rtc_us_cnfg_slp_state= slp_state;
                    nvm_parameter_write(NVM_DATA,USER_CONFIG_SLP_STATE,read_len_from_nvm_idf(USER_CONFIG_SLP_STATE,NVM_DATA),(uint8_t*)&slp_state);
                    //nvm_commit(NVM_DATA);
                    //SLOW_RAM need to change
                    convert_hour_min_to_epoch(usr_prms_rec.inactive_time,usr_prms_rec.inactive_dur,1);
                check_pending_remdrs_process();
                ESP_LOGW(TAG_SWB,"nact slp ");
                    //here we need to calculate the sleep strt and end time of next schedule 
                }
            }
            else if(curr_time < slp_sch_end_time)
            {
                //NEED TO CHECK AND CHANGE 
                slp_state=SLP_ENTERED;
                rtc_us_cnfg_slp_state= slp_state;
                ESP_LOGW(TAG_SWB," act  slp ");
                nvm_parameter_write(NVM_DATA,USER_CONFIG_SLP_STATE,read_len_from_nvm_idf(USER_CONFIG_SLP_STATE,NVM_DATA),(uint8_t*)&slp_state);
                //SLOW_RAM need to change
                 //nvm_commit(NVM_DATA);
                os_timer_update_config(&sleep_hndl,10000,0);
                /* uint8_t ret = esp_sleep_enable_timer_wakeup(remain_sleep_dur*1000000ULL);
                   esp_sleep_enable_ext0_wakeup(drv_pin.intr_2,1); //interrupt trigggred when goes to high
                   esp_sleep_enable_ext1_wakeup((1ULL<<CHARGER_PIN)|(1ULL<< BUTTON_PIN),0);
                   dimmer_RGB_off();
                   if(ret==ESP_OK)
                   {
                   ESP_LOGW(TAG_SWB,"slp ret succ%d",ret);
                   }
                   esp_deep_sleep_start();*/
            }
        }
        else
        {
            if(slp_state!=NO_SLP_PROCESS)
            {
                slp_state=SLP_RCVD;
                rtc_us_cnfg_slp_state= slp_state;
                nvm_parameter_write(NVM_DATA,USER_CONFIG_SLP_STATE,read_len_from_nvm_idf(USER_CONFIG_SLP_STATE,NVM_DATA),(uint8_t*)&slp_state);
             //SLOW_RAM need to change
             //nvm_commit(NVM_DATA);
                convert_hour_min_to_epoch(usr_prms_rec.inactive_time,usr_prms_rec.inactive_dur,1);
            }
        }
    }
    else
    {
        ESP_LOGW(TAG_SWB," sch_rcv_nt_entrd ");
        if(slp_state!=NO_SLP_PROCESS && slp_state!= SLP_RCVD)
        {
            slp_state=SLP_RCVD;
            rtc_us_cnfg_slp_state= slp_state;
            nvm_parameter_write(NVM_DATA,USER_CONFIG_SLP_STATE,read_len_from_nvm_idf(USER_CONFIG_SLP_STATE,NVM_DATA),(uint8_t*)&slp_state);
            //nvm_commit(NVM_DATA);
            ////SLOW_RAM need to change
            convert_hour_min_to_epoch(usr_prms_rec.inactive_time,usr_prms_rec.inactive_dur,1);
        }
    }
    //nvm_commit(NVM_DATA);
    get_wakeup_source(WAKEUP_BY_USER_CONFIG_SLEEP);
}

double rtc_calibrate()
{
    uint32_t cal = esp_clk_slowclk_cal_get();        // Q13.19 period value
    double period_us = (double)cal / (1 << 19);     // Real period in μs
    double freq_hz = 1e6 / period_us;                // Accurate slow clock freq
    printf("Slow clk period = %.3f μs (%.0f Hz)\n", period_us, freq_hz);
    return freq_hz;
}



void ctrl_state_hdlr_init(void)
{
    //start initalize based on capability supportfrom nvm
    i2c_master_init(drv_pin.i2c_scl,drv_pin.i2c_sda);
    printf(" scl1 --> %d   sda1--> %d\n",drv_pin.i2c_scl2,drv_pin.i2c_sda2);
    i2c_drv_init(drv_pin.i2c_scl2,drv_pin.i2c_sda2);
    dimmer_led_deconfig();
    dimmer_RGB_off();
    //charger_init(drv_pin.charg_gpio);
    btry_init();
    //and_gpio_config(AND_PIN);
    color_patrn_confg();
    ESP_LOGW(TAG_SWB,"ptrn %d tm %d", remainder_not.pattern,remainder_not.time);
    float scale_full_cont = 0;
    unsigned long fnl_offset = 0;
    //uint8_t valid_drink_time=0;
    nvm_parameter_read(NVM_DATA,NVM_LOADCELL_SCALE,read_len_from_nvm_idf(NVM_LOADCELL_SCALE, NVM_DATA),(uint8_t*)&scale_full_cont);
    nvm_parameter_read(NVM_DATA,NVM_LOADCELL_OFFSET,read_len_from_nvm_idf(NVM_LOADCELL_OFFSET, NVM_DATA),(uint8_t*)&fnl_offset);
    HX711_set_offset(fnl_offset);
    HX711_set_scale(scale_full_cont);

    get_config_param_from_nvm();
    get_periodic_data();
    update_slp_mode_sts();
    custom_os_timer_create(&max_cons_tmr_hndl,MAX_CONSM_TIME,&max_cons_tmr_cb,"MX CNSMPTN TMR",0,0,0);
    custom_os_timer_create(&cont_periodic_dta_snd_tmr_hdle,SWB_PERIODIC_NOTIFY_TMR_VALUE,&swb_periodic_notify_cb,"SWB_prd_tmr ",1,0,0);
    custom_os_timer_create(&msrmt_timer_hndl,MSRMNT_DUR,&msrmnt_tmr_exp_cb,"MSRMNT TMR",0,0,0); 
    custom_os_timer_create(&read_timer_hndl,READ_DUR,&read_tmr_exp_cb,"RD TMR",0,0,0); 
    custom_os_timer_create(&snze_tmr_hndl,SNOZE_TIME*MIN_TO_MILISEC,&snz_tmr_exp_cb,"SNZ TMR",0,0,0);
    custom_os_timer_create(&rmndr_tmr_hndl,RMNDR_TIME*MIN_TO_MILISEC,&rmndr_tmr_exp_cb,"RMDR TMR",0,0,0);
    custom_os_timer_create(&fresh_nes_tmr_hndle,FRESH_TIME*MIN_TO_MILISEC,&fresh_nes_tmr_exp_cb,"FRSH TMR",0,0,0);
    custom_os_timer_create(&sleep_hndl,MIN_TO_MILISEC,&sleep_exp_tmr_exp_cb,"SLP TIMER",0,0,0);  //NEED TO REMOVEEEE
    custom_os_timer_create(&data_rcv_check_tmr_hndle,MIN_TO_MILISEC,&data_rcv_check_tmr_exp_cb,"DAT_RCV_CHK_TMR",0,0,0);
    custom_os_timer_create(&idle_tmr_timeout_hndle,MIN_TO_MILISEC,&idle_timeout_tmr_exp_cb,"IDL T/O TMR",0,0,0);
    custom_os_timer_create(&low_btry_led_tmr,LOW_BTRY_INDICATION_TIME,&low_btry_led_tmr_cb,"lw btr Ld Tmr",1,0,0);
    custom_os_timer_create(&connectivity_on_state_tmr,MIN_TO_MILISEC,&connectivity_on_state_tmr_cb,"cnctvt_on_st_Tmr",0,0,0);
    custom_os_timer_create(&btry_tmr_hndle,BAT_PRDIC_TMR,&btry_volt_prdic_cb,"btry_prdic_tmr",1,0,0);
    custom_os_timer_create(&pattern_one_handle,MIN_TO_MILISEC,&pattern_one,"pttrn 1",0,0,0);
    custom_os_timer_create(&deep_sleep_nf_handle,MIN_TO_MILISEC,&non_func_btry_slp_cb,"lw btry_dp_slp",0,0,0);
    custom_os_timer_create(&charge_tmr_hlr,charge_process_time,&charge_processing,"chrg prcs",0,0,0);
    custom_os_timer_create(&sleep_state_handle,SEC_TO_MILLISEC,&slp_state_process_cb,"slp_st_prc",0,0,0);
    custom_os_timer_create(&adxl_fsm_tmr_hlr,1,&adxl_fsm_cb,"adxl_fsm",0,0,0);
    custom_os_timer_create(&inact_error_tmr,30000,&inact_error_cb,"inact err cb",0,0,0);
    custom_os_timer_create(&charger_intr_hlr,1000,&charge_processing,"chrg prc intr",0,0,0);
    custom_os_timer_create(&ping_msg_tmr,PING_NOT_TMR,&ping_tmr_cb,"ping_not_tmr",1,0,0);
    nvm_parameter_read(NVM_DATA,NVM_FACTORY_RESET_FLG,read_len_from_nvm_idf(NVM_FACTORY_RESET_FLG,NVM_DATA),(uint8_t*)&factory_reset_flg);
    printf("wdt_rst_check_flag %d factory_reset_flg%d ",wdt_rst_check_flag,factory_reset_flg); 
    if(wdt_rst_check_flag && factory_reset_flg==0)
    {
       printf("device_pwr_on");
        queue_event_send(CTRLR_THREAD,DEV_PWR_ON,NULL,0,IPC_THREAD_CONTEXT,PLD_NOT_PRESENT,IPC_PLD_FREE_NOT_REQ,controller_queue);

    }
    else
    {
        if(factory_reset_flg)
        {
            ESP_LOGW(TAG_SWB,"fctr rst flg SWB");
            factory_reset_flg=0;
            nvm_parameter_write(NVM_DATA,NVM_FACTORY_RESET_FLG,read_len_from_nvm_idf(NVM_FACTORY_RESET_FLG,NVM_DATA),(uint8_t*)&factory_reset_flg);
            nvm_commit(NVM_DATA);
            os_task_delay(1000 / portTICK_PERIOD_MS);
            put_dev_into_sleep_mode();
        }
    }
    nvm_parameter_read(NVM_DATA,NVM_VALID_DRINK_TIME_THRESH,read_len_from_nvm_idf(NVM_VALID_DRINK_TIME_THRESH,NVM_DATA),(uint8_t*)&valid_drink_time);
    if(valid_drink_time==0)
    {
        valid_drink_time=5; //secs
    }
    nvm_parameter_read(NVM_DATA,NVM_CF_FACTOR,read_len_from_nvm_idf(NVM_CF_FACTOR, NVM_DATA),(uint8_t*)&CF_FACTOR);
    if(esp_reset_reason()==ESP_RST_BROWNOUT|| esp_reset_reason() == ESP_RST_POWERON)
    {
    nvm_parameter_read(NVM_DATA,USER_CONFIG_SLP_STATE,read_len_from_nvm_idf(USER_CONFIG_SLP_STATE,NVM_DATA),(uint8_t*)&slp_state);
    nvm_parameter_read(NVM_DATA,NVM_USER_CONFIG_SLP_STRT_TIME,read_len_from_nvm_idf(NVM_USER_CONFIG_SLP_STRT_TIME,NVM_DATA),(uint8_t*)&slp_sch_strt_time);
    nvm_parameter_read(NVM_DATA,NVM_USER_CONFIG_SLP_END_TIME,read_len_from_nvm_idf(NVM_USER_CONFIG_SLP_END_TIME,NVM_DATA),(uint8_t*)&slp_sch_end_time);
    
    }
    else
    {
    
        slp_state=rtc_us_cnfg_slp_state;
        slp_sch_strt_time=rtc_us_cnfg_slp_strt_time;
        slp_sch_end_time =rtc_us_cnfg_slp_end_time;
    }
    if(Provisioning_status_read_from_flash() == 1)
    {
        if(slp_state!=NO_SLP_PROCESS)
        {
            if(rtc_us_slp_wk==1)
            {
                get_wakeup_source(WAKEUP_BY_USER_CONFIG_SLEEP);
            } 
            if(rtc_us_slp_wk==2)
            {
                get_wakeup_source(SLP_RCVD_WAKEUP_BY_USER_CONFIG_SLEEP);
            }    
            if(rtc_ptrn_slp_wk==1)
            {
                get_wakeup_source(WAKEUP_BY_PATTERN_SLP_TIME);
            }
           if (rtc_us_tmr ==1)
           {
                get_wakeup_source(WAKEUP_US_TMR);
           }
           if(rtc_trv_slp ==1)
           {
               get_wakeup_source(SLP_WKUP_DBL_INACT);
           }
        }

        else if(rtc_ptrn_slp_wk==1)
        {
            get_wakeup_source(WAKEUP_BY_PATTERN_SLP_TIME);
        }
        else if (rtc_us_tmr ==1)
        {
            get_wakeup_source(WAKEUP_US_TMR);
        }
        else if(rtc_trv_slp==1)
        {
            get_wakeup_source(SLP_WKUP_DBL_INACT);
        }
        else
        {
            get_wakeup_source(NO_SLEEP);
        }
    }
    else
    {
        get_wakeup_source(FRESH_START);
    }

    uint8_t pin_status = get_chrge_value();
    ESP_LOGW(TAG_SWB,"rst_pin sts %d",pin_status);
    if (pin_status == CHARGE_DISCONNECTED)
    {
        charger_state = CHARGE_DISCONNECTED;
    }
    else
    {
        charger_state = CHARGE_CONNECTED;
    }
    uint8_t ctr=0;

   /*
    while(1)
    {
        const_glow_on(0,0, 255);
        os_task_delay(5000 / portTICK_PERIOD_MS);
        const_glow_on(0,255, 0);
        os_task_delay(5000 / portTICK_PERIOD_MS);
        const_glow_on(255,0,0);
        float bat_vol = npm1300_read_vbat();
        printf(" battery voltage %f\n",bat_vol);
        ctr++;
        printf(" ctr count %d\n",ctr);
        if(ctr==5)
        {
            gpio_set_level(4,0);
        }

    }
    */
    //btry_adc_periodic_start();
}
void ctrl_state_hdlr(void* pvParameters)
{
    controller_event_info controller_event;
    ctrl_state_hdlr_init();
    while(1)
    {
        if(xQueueReceive(controller_queue,(void*)&controller_event,portMAX_DELAY) == pdPASS )
        {
            ESP_LOGW(TAG_SWB,"SWB_hdlr_ent SWB_ste %d Evnt Rcvd %d frm intf %d",swb_curr_state,controller_event.event, controller_event.intf_type );
            switch((controller_event.intf_type)&(0x3F))
            {
                case LOAD_CELL:
                case ACCEL_METER:
                    swb_ste_hdlr_func[swb_curr_state](&controller_event);
                    break;
                case CTRLR_THREAD:
                    if((controller_event.event >= EXIT_PAIRING_EVENT) && (controller_event.event <= AP_STA_CONFIG))
                    {
                        pairing_connectivity_event_hdlr(&controller_event);
                    }
                    else
                    {
                        swb_ste_hdlr_func[swb_curr_state](&controller_event);
                    }
                    break;
                case BATTERY_DRV:
                    swb_ste_hdlr_func[swb_curr_state](&controller_event);
                    break;
                case DBL_TAP:
                    travelling_mode(&controller_event);
                    break;
                default:
                    ESP_LOGW(TAG_SWB, "Def Case print rcvd %d",controller_event.intf_type);
            }
            free_msg_payload(controller_event.intf_type,controller_event.pld.pld_ptr,controller_event.event);
        }
        ESP_LOGW(TAG_SWB,"SWB_hdlr_ent ext SWB %d Evnt proc %d frm intf %d",swb_curr_state,controller_event.event, controller_event.intf_type );
    }
}


void pwr_off_state_hdlr(controller_event_info* pwr_off_state_event)
{
    ESP_LOGW(TAG_SWB,"pwr_of_st_evnt rcvd evnt=%d",pwr_off_state_event->event);
    switch(pwr_off_state_event->event)
    {
        case DEV_PWR_ON:
            {
                if(Provisioning_status_read_from_flash() == 1)
                {
                    queue_event_send(CTRLR_THREAD,CONNECIVITY_MODE,NULL,0,IPC_THREAD_CONTEXT,PLD_NOT_PRESENT,IPC_PLD_FREE_NOT_REQ,controller_queue);
                }
                else
                {
                    //queue_event_send(CTRLR_THREAD,PAIRING_MODE,NULL,0,IPC_THREAD_CONTEXT,PLD_NOT_PRESENT,IPC_PLD_FREE_NOT_REQ,controller_queue);
                }
                if (((usr_prms_rec.en_dis_alert_nofi & (1<<CNST_GLW_ENDIS_BIT))>>CNST_GLW_ENDIS_BIT)==1)
                {
                if (bottle_led_not != 0)
                    const_glow_on(bottle_led_not & 0xFF,(bottle_led_not >> 8)& 0xFF, (bottle_led_not >> 16)& 0xFF);
                else
                    const_glow_on(255,255, 0);
                }
               else
                {
                 const_glow_off();
                }
                nvm_parameter_read(NVM_DATA,NVM_RECAL_SCS_FLG,read_len_from_nvm_idf(NVM_RECAL_SCS_FLG, NVM_DATA),(uint8_t*)&recal_sts_flag);
                uint32_t adxl_err_flg = 0;
                //nvm_parameter_read(NVM_DATA,NVM_SENS_ERR,read_len_from_nvm_idf(NVM_SENS_ERR, NVM_DATA),(uint8_t*)&adxl_err_flg);
                nvm_parameter_read(NVM_DATA,ADXL_ERR_FLG,read_len_from_nvm_idf(ADXL_ERR_FLG,NVM_DATA),(uint8_t*)&adxl_err_flg);
                ESP_LOGW(TAG_SWB,"ADXL_ERR_FLG %d",adxl_err_flg);
                if((adxl_err_flg & 0x01 ) ==0)
                {
                    accel_start();
                    accl_interrupt_config(drv_pin.intr_2,drv_pin.intr_1);
                    nvm_parameter_read(NVM_DATA,ADXL_ERR_CNT,read_len_from_nvm_idf(ADXL_ERR_CNT,NVM_DATA),(uint8_t*)&inactivity_error_metric_cnt);

                }
                else
                {
                   uint32_t  rem_notify =0; 
                    rem_notify = 1 << REM_ADXL_ERR;
                    rtc_swb_ntfy=1 << REM_ADXL_ERR;
                    nvm_parameter_write(NVM_DATA,SWB_NOTIFY_STS,read_len_from_nvm_idf(SWB_NOTIFY_STS, NVM_DATA),(uint8_t*)&rem_notify);
                    //nvm_commit(NVM_DATA);
                    Con_notify_sts((uint8_t*)&rem_notify,CON_NOTIFY_STS,sizeof(rem_notify),0,NOTIFY,0);

                }
#if 0
                    sens_err_notify((uint8_t*)&adxl_err_flg,SENS_ERR_NOTIFY,sizeof(adxl_err_flg),0,NOTIFY,0);
                uint8_t reck=0;
                nvm_parameter_read(NVM_DATA,NVM_SENS_REC,read_len_from_nvm_idf(NVM_SENS_REC,NVM_DATA),(uint8_t*)&reck);
                if(reck&0x01)
                {
                    adxl_err_flg =0;
                    nvm_parameter_write(NVM_DATA,NVM_SENS_ERR,read_len_from_nvm_idf(NVM_SENS_ERR,NVM_DATA),(uint8_t*)&adxl_err_flg);
                    nvm_commit(NVM_DATA);
                }
#endif 
                //queue_event_send(UI_NTFY_FSM,DEV_PWR_ON,NULL,0,IPC_THREAD_CONTEXT,PLD_NOT_PRESENT,IPC_PLD_FREE_NOT_REQ,notify_queue); // need to cmd this in future due to thread block by accel it was handled
                if(recal_sts_flag==1)
                {
                    if(esp_reset_reason()==ESP_RST_BROWNOUT|| esp_reset_reason() == ESP_RST_POWERON)
                    {
                    ESP_LOGW(TAG_SWB,"rcl_sts_flg=1 ");
                    swb_curr_state=MSRNG_STATE;
                     //valid cnsmptn chk needed here
                    queue_event_send(CTRLR_THREAD,FIRST_TIME_MEASURE,NULL,0,IPC_THREAD_CONTEXT,PLD_NOT_PRESENT,IPC_PLD_FREE_NOT_REQ,controller_queue);
                    }
                    else
                    {
                        swb_curr_state=IDLE_STATE;
                    }
                }
                else
                {
                    s_con_recal_resp con_recal_resp_1={0};
                    con_recal_resp_1.cal_ste=RECAL_NOT_COMPLED;
                    con_recal_resp_1.last_cal_cmd=0;
                    con_recal_resp_1.last_cal_cmd_sts=4;
                    recal_upd_val(&con_recal_resp_1);
                    swb_curr_state=CAL_STATE;
                }
                btry_adc_periodic_start();
            }
            break;
        case SLP_REQ_TMR_EXPRY:
            {
                ESP_LOGW(TAG_SWB,"slp_req pwr_of %d",pwr_off_state_event->event);
            }
            break;
        case SLP_WKE_UP_TMR_EXPRY:
            {
                ESP_LOGW(TAG_SWB,"slp_wkup pwr_of %d",pwr_off_state_event->event);
            }
            break;
        case CHARGE_STS:
            {
                //os_timer_update_config(&charge_tmr_hlr,charge_process_time,0);
                chrg_wrking_state(CHARGE_DETECT);
            }
            break;  
        case PRDIC_TMR_EXP:
            send_periodic_data_swb();
            break;
        case TIME_RESYNCED:
        case TIME_SYNC_RES:
        case TIME_OUT_OF_SYNC:
        case CONNECTIVITY_YES:
        case CONNECTIVITY_NO:
        case NVM_COMMIT_EVENT:
            common_event_hdlr(pwr_off_state_event);
            break;
        case CHARGER_ERROR:
        {
                uint32_t chrg_error = (pwr_off_state_event->pld.pld_data);
                nvm_parameter_write(NVM_DATA,SWB_NOTIFY_STS,read_len_from_nvm_idf(SWB_NOTIFY_STS, NVM_DATA),(uint8_t*)& chrg_error);
                Con_notify_sts((uint8_t*)&chrg_error,CON_NOTIFY_STS,sizeof(chrg_error),0,NOTIFY,0);
                if(error_detect_led_not !=0)
                 pattern((error_detect_led_not & 0xFF) ,((error_detect_led_not>>8)&0xFF),((error_detect_led_not>>16)&0xFF),((error_detect_led_not>>32)&0x03),((error_detect_led_not>>40)&0xFF),((error_detect_led_not>>24)&0xFF),0);
                else
                pattern(255,0,0,BREATHE_PATTERN,2,25,0);
            break;        
        }
        case ACTIVITY_INTRP_DEDUCTN_FAIL:
        case INACTIVITY_INTRP_DEDUCTN_FAIL:
        case FIRST_TIME_MEASURE:
        case RECAL_REQ:
        case EMT_RECAL_SCS:
        case EMT_RECAL_FAIL:
        case MEAS_TIMER_EXPIRY:
        case PEND_SLEP_REQ:
        case LODCL_DATA_ERROR:
        case NO_BOTTLE_MEASURE_CHECK:
        case LDCL_OR_ADXL_RECOVERY:
        case FUNC_TO_NON_FUNC_LOW_BTRY_DTD:
        case NORM_TO_FUNC_LOW_BTRY_DTD:
        case NORM_TO_HIGH_BTRY_VOLT_DTD:
        case MEAS_CMPLTD:
        case SHUT_DWN_EVNT:
        case RMNDR_TMR_EXPRY:
        case FRESH_NES_TMR_EXPRY:
        case SNZ_TMR_EXPRY:
        case ACT_INTR:
        case INACT_INTR:
        case SELF_RECAL_REQ:
        case FUL_RECAL_SCS:
        case FUL_RECAL_FAIL:
        default:
            ESP_LOGW(TAG_SWB,"pwr_of_ste_evnt %d",pwr_off_state_event->event);
            break;

    }
}

void cal_state_hdlr(controller_event_info* cal_state_event)
{
    ESP_LOGW(TAG_SWB,"cl_ste_rcvd evnt=%d",cal_state_event->event);
    switch (cal_state_event->event)
    {
        case ACT_INTR:
            {
                uint8_t prod_test;
                nvm_parameter_read(NVM_DATA,NVM_PROD_TEST,read_len_from_nvm_idf(NVM_PROD_TEST, NVM_DATA),&prod_test);
                if (prod_test == 1)
                {
                    uint8_t reg_data=i2c_read_reg(ADXL345_SENSOR_ADDR,ADXL345_REG_INT_SOURCE);
                    ESP_LOGW(TAG_SWB,"act intrp cl_ste %d",reg_data);
                    pr_ready(ADXL_CHECK);
                    return;
                }


                //inform to lodcel FSM 
                //if user not connected device stuck in cal state , of then connected device doesn't change the state 
                //device stuck in cal state 

                uint8_t reg_data=i2c_read_reg(ADXL345_SENSOR_ADDR,ADXL345_REG_INT_SOURCE);
                //ldcl_func[ldcl_cur_ste](ACT);
                ESP_LOGW(TAG_SWB,"act intrp cl_ste %d",reg_data);

            }
            break;
        case INACT_INTR:
            {
                uint8_t prod_test;
                nvm_parameter_read(NVM_DATA,NVM_PROD_TEST,read_len_from_nvm_idf(NVM_PROD_TEST, NVM_DATA),&prod_test);
                if (prod_test == 1)
                {
                    uint8_t reg_data=i2c_read_reg(ADXL345_SENSOR_ADDR,ADXL345_REG_INT_SOURCE);
                    ESP_LOGW(TAG_SWB,"act intrp cl_ste %d",reg_data);

                    pr_ready(ADXL_INACT_CHECK);
                    uint8_t data=0;
                    nvm_parameter_write(NVM_DATA,NVM_PROD_TEST,read_len_from_nvm_idf(NVM_PROD_TEST, NVM_DATA),(uint8_t*)&data);
                    //nvm_commit(NVM_DATA);
                    return;
                }

                //inform to lodcel FSM 
                uint8_t reg_data=i2c_read_reg(ADXL345_SENSOR_ADDR,ADXL345_REG_INT_SOURCE);
                ESP_LOGW(TAG_SWB,"inact intrp cl_ste %d",reg_data);
            }
            break;
        case SHUT_DWN_EVNT:
            {   

                uint32_t rem_notify = 0;
                rem_notify = 1 << REM_SHT_DWN;
                rtc_swb_ntfy=1 << REM_SHT_DWN;
                nvm_parameter_write(NVM_DATA,SWB_NOTIFY_STS,read_len_from_nvm_idf(SWB_NOTIFY_STS, NVM_DATA),(uint8_t*)&rem_notify);
                //nvm_commit(NVM_DATA);
                Con_notify_sts((uint8_t*)&rem_notify,CON_NOTIFY_STS,sizeof(rem_notify),0,NOTIFY,0);
                ESP_LOGW(TAG_SWB,"sht_dwn_strt");
                deep_slp_entered=1;
                rtc_dp_slp= deep_slp_entered;
                nvm_parameter_write(NVM_DATA,NVM_DEEP_SLEEP_ENTERED,read_len_from_nvm_idf(NVM_DEEP_SLEEP_ENTERED,NVM_DATA),(uint8_t*)&deep_slp_entered);
                //nvm_commit(NVM_DATA);
                swb_curr_state=CONTAINER_PWR_OFF_STATE;
                dimmer_RGB_off();
                //portDISABLE_INTERRUPTS();
                //esp_sleep_enable_ext0_wakeup(CHARGER_PIN,0);
                esp_sleep_enable_ext1_wakeup(1ULL<<AND_PIN,0); 
                //hibernation_initiate
                hibernate();
                gpio_set_level(PSHOLD_PIN, 0);
                get_wakeup_source(NO_SLEEP);
            }
            break;
        case RECAL_REQ:
            {
                ESP_LOGW(TAG_SWB,"rcl rq");
                os_timer_update_config(&read_timer_hndl,READ_DUR,0);
                recal_req_msg(cal_state_event);

                tran.trans_id=  (*(uint8_t *)cal_state_event->pld.pld_ptr);
                tran.intf =*(uint8_t *)(cal_state_event->pld.pld_ptr+1);  

            }
            break;
        case EMT_RECAL_SCS:
            {   os_timer_stop(&read_timer_hndl,0); 
                s_con_recal_resp recl_set_resp;
                uint8_t trans_id=  tran.trans_id;
                uint8_t intf = tran.intf;

                uint32_t status =(cal_state_event->pld.pld_data);
                recl_set_resp.last_cal_cmd = status & 0x03;
                recl_set_resp.last_cal_cmd_sts= (status>>2)&0xFF;
                recl_set_resp.cal_ste=(status>>11)&0X03;
                ESP_LOGI(TAG_SWB,"lst-cmd %d ",status);
                ESP_LOGW(TAG_SWB,"emt rcl scs cmd %d cmd_sts %d cl_ste %d",recl_set_resp.last_cal_cmd,recl_set_resp.last_cal_cmd_sts,recl_set_resp.cal_ste);
                con_recal_req_set_response((uint8_t*)&recl_set_resp,CON_RECAL_REQ,sizeof(s_con_recal_resp),trans_id,intf,0);
                recal_upd_val(&recl_set_resp); 



            }
            break;
        case EMT_RECAL_FAIL:
            {
                os_timer_stop(&read_timer_hndl,0);
                //Notify the user that recal fail 
                s_con_recal_resp recl_set_resp;
                uint8_t trans_id=  tran.trans_id;
                uint8_t intf = tran.intf;

                uint32_t status =(cal_state_event->pld.pld_data);
                recl_set_resp.last_cal_cmd = status & 0x03;
                recl_set_resp.last_cal_cmd_sts= (status>>2)&0xFF;
                recl_set_resp.cal_ste=(status>>11)&0X03;
                ESP_LOGI(TAG_SWB,"lst-cmd %d ",status);
                ESP_LOGW(TAG_SWB,"emt rcl fil cmd %d cmd_sts %d cl_ste %d",recl_set_resp.last_cal_cmd,recl_set_resp.last_cal_cmd_sts,recl_set_resp.cal_ste);
                con_recal_req_set_response((uint8_t*)&recl_set_resp,CON_RECAL_REQ,sizeof(s_con_recal_resp),trans_id,intf,0);
                recal_upd_val(&recl_set_resp);

                // swb_curr_state=INVALID_STATE;
            }
            break;
        case FUL_RECAL_SCS:
            {
                os_timer_stop(&read_timer_hndl,0);
                s_con_recal_resp recl_set_resp;
                uint8_t trans_id=  tran.trans_id;
                uint8_t intf = tran.intf;

                uint32_t status =(cal_state_event->pld.pld_data);
                recl_set_resp.last_cal_cmd = status & 0x03;
                recl_set_resp.last_cal_cmd_sts= (status>>2)&0xFF;
                recl_set_resp.cal_ste=(status>>11)&0X03;
                ESP_LOGI(TAG_SWB,"lst-cmd %d ",status);
                ESP_LOGW(TAG_SWB,"ful rcl scs cmd %d cmd_sts %d cl_ste %d",recl_set_resp.last_cal_cmd,recl_set_resp.last_cal_cmd_sts,recl_set_resp.cal_ste);
                con_recal_req_set_response((uint8_t*)&recl_set_resp,CON_RECAL_REQ,sizeof(s_con_recal_resp),trans_id,intf,0);
                recal_upd_val(&recl_set_resp); 
                recal_sts_flag = 1;
                nvm_parameter_write(NVM_DATA,NVM_RECAL_SCS_FLG,read_len_from_nvm_idf(NVM_RECAL_SCS_FLG,NVM_DATA),(uint8_t*)&recal_sts_flag);
                /*if(dev_in_sleep_mode)
                  {
                  queue_event_send(CTRLR_THREAD,PEND_SLEP_REQ,NULL,0,IPC_THREAD_CONTEXT,PLD_NOT_PRESENT,IPC_PLD_FREE_NOT_REQ,controller_queue);
                  }*/
                if(slp_state !=NO_SLP_PROCESS)
                {
                    queue_event_send(CTRLR_THREAD,PEND_SLEP_REQ,NULL,0,IPC_THREAD_CONTEXT,PLD_NOT_PRESENT,IPC_PLD_FREE_NOT_REQ,controller_queue);
                }
                swb_curr_state=IDLE_STATE;
                nvm_commit(NVM_DATA);
            }
            break;
        case FUL_RECAL_FAIL:
            {
                os_timer_stop(&read_timer_hndl,0);
                //Notify the user that recal fail 
                s_con_recal_resp recl_set_resp;
                uint8_t trans_id=  tran.trans_id;
                uint8_t intf = tran.intf;
                uint32_t status =(cal_state_event->pld.pld_data);
                recl_set_resp.last_cal_cmd = status & 0x03;
                recl_set_resp.last_cal_cmd_sts= (status>>2)&0xFF;
                recl_set_resp.cal_ste=(status>>11)&0X03;
                ESP_LOGI(TAG_SWB,"lst-cmd %d ",status);
                ESP_LOGW(TAG_SWB,"ful rcl fil cmd %d cmd_sts %d cl_ste %d",recl_set_resp.last_cal_cmd,recl_set_resp.last_cal_cmd_sts,recl_set_resp.cal_ste);
                con_recal_req_set_response((uint8_t*)&recl_set_resp,CON_RECAL_REQ,sizeof(s_con_recal_resp),trans_id,intf,0);
                recal_upd_val(&recl_set_resp);
                nvm_commit(NVM_DATA);

                //swb_curr_state=INVALID_STATE;
            }
            break;
        case SLP_REQ_TMR_EXPRY:
            {
                //inform the user that device goes to sleep mode after the recal process
                ESP_LOGW(TAG_SWB,"slp_rq_rcvd_cl_st %d",cal_state_event->event);
                slp_state=SLP_ENTERED;
                rtc_us_cnfg_slp_state=slp_state;
                nvm_parameter_write(NVM_DATA,USER_CONFIG_SLP_STATE,read_len_from_nvm_idf(USER_CONFIG_SLP_STATE,NVM_DATA),(uint8_t*)&slp_state);
                //SLOW_RAM need to change
                //Once low battery deducted get this from the RTC RAM and commit it in NVM storage 
                //nvm_commit(NVM_DATA);
            }
            break;
        case CHARGE_STS:
            {
                os_timer_update_config(&charge_tmr_hlr,charge_process_time,0);
            }
            break;
        case INACTIVITY_INTRP_DEDUCTN_FAIL:
            {
                //add error metrics
                //move to invalid state
                swb_curr_state=INVALID_STATE;
            }
            break;
        case ACTIVITY_INTRP_DEDUCTN_FAIL:
            {
                //add error metrics
                //move to invalid state
                swb_curr_state=INVALID_STATE;
            }
            break;
        case NORM_TO_HIGH_BTRY_VOLT_DTD:
            {
                uint8_t high_batt_flg = 0;
                if(esp_reset_reason()==ESP_RST_BROWNOUT|| esp_reset_reason() == ESP_RST_POWERON)
                {
                nvm_parameter_read(NVM_DATA,HIGH_BATT_CHG_FLG,read_len_from_nvm_idf(HIGH_BATT_CHG_FLG, NVM_DATA),(uint8_t*)&high_batt_flg);
                }
                else
                {
                  high_batt_flg=rtc_high_chrg;
                }
                if(high_batt_flg == 1 && charger_state != CHARGE_CONNECTED)
                {
                    color_patrn_confg();
                    uint32_t rem_notify = 0;
                    rem_notify = 1 << REM_BAT_BIT;
                    rtc_swb_ntfy=1 << REM_BAT_BIT;
                    nvm_parameter_write(NVM_DATA,SWB_NOTIFY_STS,read_len_from_nvm_idf(SWB_NOTIFY_STS, NVM_DATA),(uint8_t*)&rem_notify);
                   //nvm_commit(NVM_DATA);
                    Con_notify_sts((uint8_t*)&rem_notify,CON_NOTIFY_STS,sizeof(rem_notify),0,NOTIFY,0);;
                    if(pairing_mode_enable == 0)
                    {
                         if (battery_led_not!=0)
                            pattern((battery_led_not & 0xFF) ,((battery_led_not>>8)&0xFF),((battery_led_not>>16)&0xFF),((battery_led_not>>32)&0x03),((battery_led_not>>40)&0xFF),((battery_led_not>>24)&0xFF),0);
                        else   pattern(0,255,0,BREATHE_PATTERN,2,25,0);
                    }
                    high_batt_flg = 0;
                    nvm_parameter_write(NVM_DATA,HIGH_BATT_CHG_FLG,read_len_from_nvm_idf(HIGH_BATT_CHG_FLG, NVM_DATA),(uint8_t*)&high_batt_flg);
                    rtc_high_chrg=high_batt_flg;
                }
            }
            break;
        case NORM_TO_FUNC_LOW_BTRY_DTD:
            {  
            
               esp_rtc_time_sync();
             color_patrn_confg();
                uint32_t rem_notify = 0;
                rem_notify = 1 << REM_LOW_BAT_BIT;
                rtc_swb_ntfy=1 << REM_LOW_BAT_BIT;
                nvm_parameter_write(NVM_DATA,SWB_NOTIFY_STS,read_len_from_nvm_idf(SWB_NOTIFY_STS, NVM_DATA),(uint8_t*)&rem_notify);
                //nvm_commit(NVM_DATA);
                Con_notify_sts((uint8_t*)&rem_notify,CON_NOTIFY_STS,sizeof(rem_notify),0,NOTIFY,0);
                if (battery_low_led_not!=0)
                   pattern((battery_low_led_not & 0xFF) ,((battery_low_led_not>>8)&0xFF),((battery_low_led_not>>16)&0xFF),((battery_low_led_not>>32)&0x03),((battery_low_led_not>>40)&0xFF),((battery_low_led_not>>24)&0xFF),1);
                else pattern(255,0,0,CIRCULAR_PATTERN,6,75,1);
                uint8_t high_batt_flg = 0;
                if(esp_reset_reason()==ESP_RST_BROWNOUT|| esp_reset_reason() == ESP_RST_POWERON)
                {
                nvm_parameter_read(NVM_DATA,HIGH_BATT_CHG_FLG,read_len_from_nvm_idf(HIGH_BATT_CHG_FLG, NVM_DATA),(uint8_t*)&high_batt_flg);
                }
                else
                {
                  high_batt_flg=rtc_high_chrg;
                }
                if(high_batt_flg ==1)
                {
                    high_batt_flg = 0;
                    nvm_parameter_write(NVM_DATA,HIGH_BATT_CHG_FLG,read_len_from_nvm_idf(HIGH_BATT_CHG_FLG, NVM_DATA),(uint8_t*)&high_batt_flg);
                    rtc_high_chrg=high_batt_flg;
                }
            }
            break;
        case  FUNC_TO_NON_FUNC_LOW_BTRY_DTD:
            {   
               
               color_patrn_confg();
                uint32_t rem_notify = 0;
                rem_notify = 1 << REM_LOW_BAT_BIT;
                rtc_swb_ntfy=1 << REM_LOW_BAT_BIT;
                nvm_parameter_write(NVM_DATA,SWB_NOTIFY_STS,read_len_from_nvm_idf(SWB_NOTIFY_STS, NVM_DATA),(uint8_t*)&rem_notify);
                //nvm_commit(NVM_DATA);
                Con_notify_sts((uint8_t*)&rem_notify,CON_NOTIFY_STS,sizeof(rem_notify),0,NOTIFY,0);
                printf("lw btry");
                if (battery_low_led_not!=0)
                   pattern((battery_low_led_not & 0xFF) ,((battery_low_led_not>>8)&0xFF),((battery_low_led_not>>16)&0xFF),((battery_low_led_not>>32)&0x03),((battery_low_led_not>>40)&0xFF),((battery_low_led_not>>24)&0xFF),1);
                else pattern(255,0,0,CIRCULAR_PATTERN,6,75,1);
                os_timer_update_config(&deep_sleep_nf_handle,5000,0);
                uint8_t high_batt_flg = 0;
                if(esp_reset_reason()==ESP_RST_BROWNOUT|| esp_reset_reason() == ESP_RST_POWERON)
                {
                nvm_parameter_read(NVM_DATA,HIGH_BATT_CHG_FLG,read_len_from_nvm_idf(HIGH_BATT_CHG_FLG, NVM_DATA),(uint8_t*)&high_batt_flg);
                }
                else
                {
                  high_batt_flg=rtc_high_chrg;
                }
                if(high_batt_flg ==1)
                {
                    high_batt_flg = 0;
                    nvm_parameter_write(NVM_DATA,HIGH_BATT_CHG_FLG,read_len_from_nvm_idf(HIGH_BATT_CHG_FLG, NVM_DATA),(uint8_t*)&high_batt_flg);
                    rtc_high_chrg=high_batt_flg;
                }
                nvm_commit(NVM_DATA);
            }
            break;
        case SLP_WKE_UP_TMR_EXPRY:
            {
                //deep sleep was handled hence this event may triggered in cal state 
                if(slp_state==SLP_ENTERED)
                {
                    //slp_state=NO_SLP_PROCESS;
                    //check the enable , disable bit and time from NVM 
                    slp_state=SLP_RCVD;
                    rtc_us_cnfg_slp_state=slp_state;
                    nvm_parameter_write(NVM_DATA,USER_CONFIG_SLP_STATE,read_len_from_nvm_idf(USER_CONFIG_SLP_STATE,NVM_DATA),(uint8_t*)&slp_state);
                    //nvm_commit(NVM_DATA);
                    ///SLOW_RAM need to change
                    //Once low battery deducted get this from the RTC RAM and commit it in NVM storage
                    convert_hour_min_to_epoch(usr_prms_rec.inactive_time,usr_prms_rec.inactive_dur,1);
                    //here we need to start the next schedule process
                }
                check_pending_remdrs_process();
            }
            break;
        case PRDIC_TMR_EXP:
            send_periodic_data_swb();
             break;

        case TIME_RESYNCED:
        case TIME_SYNC_RES:
        case TIME_OUT_OF_SYNC:
        case CONNECTIVITY_YES:
        case CONNECTIVITY_NO:
        case NVM_COMMIT_EVENT:
            common_event_hdlr(cal_state_event);
            break;
        case CHARGER_ERROR:
        {
                uint32_t chrg_error = (cal_state_event->pld.pld_data);
                nvm_parameter_write(NVM_DATA,SWB_NOTIFY_STS,read_len_from_nvm_idf(SWB_NOTIFY_STS, NVM_DATA),(uint8_t*)& chrg_error);
                Con_notify_sts((uint8_t*)&chrg_error,CON_NOTIFY_STS,sizeof(chrg_error),0,NOTIFY,0);
                if(error_detect_led_not !=0)
                 pattern((error_detect_led_not & 0xFF) ,((error_detect_led_not>>8)&0xFF),((error_detect_led_not>>16)&0xFF),((error_detect_led_not>>32)&0x03),((error_detect_led_not>>40)&0xFF),((error_detect_led_not>>24)&0xFF),0);
                else
                pattern(255,0,0,BREATHE_PATTERN,2,25,0);
                
        }
        break;
        case DEV_PWR_ON:
        case FIRST_TIME_MEASURE:
        case MEAS_TIMER_EXPIRY:
        case PEND_SLEP_REQ:
        case LODCL_DATA_ERROR:
        case NO_BOTTLE_MEASURE_CHECK:
        case LDCL_OR_ADXL_RECOVERY:
        case MEAS_CMPLTD:
        case RMNDR_TMR_EXPRY:
        case FRESH_NES_TMR_EXPRY:
        case SNZ_TMR_EXPRY:
        case SELF_RECAL_REQ:
        default:
            ESP_LOGW(TAG_SWB,"cl_ste_evnt %d",cal_state_event->event);
            break;
    }
}
void idle_state_hdlr(controller_event_info* idle_state_event)
{

    ESP_LOGW(TAG_SWB,"idl_ste_evnt rcvd evnt=%d",idle_state_event->event);
    switch (idle_state_event->event)
    {
        case ACT_INTR:
            {
                uint8_t reg_data=i2c_read_reg(ADXL345_SENSOR_ADDR,ADXL345_REG_INT_SOURCE);
                ESP_LOGW(TAG_SWB,"act_intr_idl %x\n",reg_data);
                if(read_time_sync_status())
                {
                consum_strt_time=get_time();
                }
                rtc_cnsmptn_strt_time=consum_strt_time;
                nvm_parameter_write(NVM_DATA,NVM_CONSUMP_STRT_TIME,read_len_from_nvm_idf(NVM_CONSUMP_STRT_TIME, NVM_DATA),(uint8_t*)&consum_strt_time); //need to check the power off scenario's for session strt and end time
                //SLOW_RAM store 

                ESP_LOGW(TAG_SWB,"idl cnsm tm %ld",consum_strt_time);
                os_timer_update_config(&max_cons_tmr_hndl,MAX_CONSM_TIME,0);
                flag.max_cons_timer = 1;
                if(comucatn_fsm_state == CONECTIVITY_ON_STATE)
                {
                    os_timer_stop(&connectivity_on_state_tmr,0);
                    comucatn_fsm_state = IDLE_EVENTS_PROCESING_STATE;
                }
                //ldcl_func[ldcl_cur_ste](ACT);
                swb_curr_state = USG_STATE;
                //os_timer_update_config(&btry,30000, 0);
            }
            break;
        case INACT_INTR:
            {
                uint8_t reg_data=i2c_read_reg(ADXL345_SENSOR_ADDR,ADXL345_REG_INT_SOURCE);
                ESP_LOGW(TAG_SWB,"inact_intr_idl %x\n",reg_data);
                if(comucatn_fsm_state == CONECTIVITY_ON_STATE)
                {
                    os_timer_stop(&connectivity_on_state_tmr,0);
                    comucatn_fsm_state = IDLE_EVENTS_PROCESING_STATE;
                }
            }
            break;
        case SHUT_DWN_EVNT:
            {
                if(comucatn_fsm_state == CONECTIVITY_ON_STATE)
                {
                    os_timer_stop(&connectivity_on_state_tmr,0);
                    comucatn_fsm_state = IDLE_EVENTS_PROCESING_STATE;
                }//no need device entered into sleep mode

                uint32_t rem_notify = 0;
                rem_notify = 1 << REM_SHT_DWN;
                rtc_swb_ntfy=1 << REM_SHT_DWN;
                nvm_parameter_write(NVM_DATA,SWB_NOTIFY_STS,read_len_from_nvm_idf(SWB_NOTIFY_STS, NVM_DATA),(uint8_t*)&rem_notify);
                //nvm_commit(NVM_DATA);
                Con_notify_sts((uint8_t*)&rem_notify,CON_NOTIFY_STS,sizeof(rem_notify),0,NOTIFY,0);
                ESP_LOGW(TAG_SWB,"sht_dwn_strt");
                deep_slp_entered=1;
                rtc_dp_slp= deep_slp_entered;
                nvm_parameter_write(NVM_DATA,NVM_DEEP_SLEEP_ENTERED,read_len_from_nvm_idf(NVM_DEEP_SLEEP_ENTERED,NVM_DATA),(uint8_t*)&deep_slp_entered);
                //nvm_commit(NVM_DATA);
                swb_curr_state=CONTAINER_PWR_OFF_STATE;
                dimmer_RGB_off();
                //portDISABLE_INTERRUPTS();
                //esp_sleep_enable_ext0_wakeup(CHARGER_PIN,0);
                esp_sleep_enable_ext1_wakeup(1ULL<<AND_PIN,0);
                 hibernate(); //deep sleep not working when charge get connected 
                 gpio_set_level(PSHOLD_PIN, 0);
                get_wakeup_source(NO_SLEEP);
            }
            break;
        case RECAL_REQ:
            {
                //process the request and send the request to LDCL FSM
                //send the recalibration start indication to app
                ESP_LOGW(TAG_SWB,"rcl rq idl");
                os_timer_update_config(&read_timer_hndl,READ_DUR,0);
                recal_req_msg(idle_state_event);
                tran.trans_id=  (*(uint8_t *)idle_state_event->pld.pld_ptr);
                tran.intf =*(uint8_t *)(idle_state_event->pld.pld_ptr+1);
#if 0
                s_con_recal_resp con_recal_resp_2={0};
                con_recal_resp_2.cal_ste=RECAL_NOT_COMPLED;
                con_recal_resp_2.last_cal_cmd=0;
                con_recal_resp_2.last_cal_cmd_sts=4;
                recal_upd_val(&con_recal_resp_2);
#endif
                if(comucatn_fsm_state == CONECTIVITY_ON_STATE)
                {
                    os_timer_stop(&connectivity_on_state_tmr,0);
                    comucatn_fsm_state = IDLE_EVENTS_PROCESING_STATE;
                }
            }
            break;
        case SLP_REQ_TMR_EXPRY:
            {
                if(comucatn_fsm_state == CONECTIVITY_ON_STATE)
                {
                    os_timer_stop(&connectivity_on_state_tmr,0);
                    comucatn_fsm_state = IDLE_EVENTS_PROCESING_STATE;
                }
                sleep_mode_actions();
            }
            break;
        case SLP_WKE_UP_TMR_EXPRY:
            {
                if(slp_state==SLP_ENTERED)
                {
                    //slp_state=NO_SLP_PROCESS;
                    slp_state=SLP_RCVD;
                    rtc_us_cnfg_slp_state=slp_state;
                    nvm_parameter_write(NVM_DATA,USER_CONFIG_SLP_STATE,read_len_from_nvm_idf(USER_CONFIG_SLP_STATE,NVM_DATA),(uint8_t*)&slp_state);
                    //nvm_commit(NVM_DATA);
                    //SLOW_RAM need to change
                    //Once low battery deducted get this from the RTC RAM and commit it in NVM storage

                    convert_hour_min_to_epoch(usr_prms_rec.inactive_time,usr_prms_rec.inactive_dur,1);
                    //here we need to start the next schedule process
                }
                if(comucatn_fsm_state == CONECTIVITY_ON_STATE)
                {
                    os_timer_stop(&connectivity_on_state_tmr,0);
                    comucatn_fsm_state = IDLE_EVENTS_PROCESING_STATE;
                }
                check_pending_remdrs_process();
            }
            break;
        case PEND_SLEP_REQ:
            {
                if(comucatn_fsm_state == CONECTIVITY_ON_STATE)
                {
                    os_timer_stop(&connectivity_on_state_tmr,0);
                    comucatn_fsm_state = IDLE_EVENTS_PROCESING_STATE;
                }
                pending_user_config_sleep_process();
            }
            break;
        case CHARGE_STS:
            {
                if(comucatn_fsm_state == CONECTIVITY_ON_STATE)
                {
                    os_timer_stop(&connectivity_on_state_tmr,0);
                    comucatn_fsm_state = IDLE_EVENTS_PROCESING_STATE;
                }
                os_timer_update_config(&charge_tmr_hlr,charge_process_time,0);
            }
            break;
        case ACTIVITY_INTRP_DEDUCTN_FAIL:
            {
                if(comucatn_fsm_state == CONECTIVITY_ON_STATE)
                {
                    os_timer_stop(&connectivity_on_state_tmr,0);
                    comucatn_fsm_state = IDLE_EVENTS_PROCESING_STATE;
                }

                //add error metrics TBD FSM doc 
            }
            break;
         case NORM_TO_HIGH_BTRY_VOLT_DTD:
            {
                uint8_t high_batt_flg = 0;
                if(esp_reset_reason()==ESP_RST_BROWNOUT|| esp_reset_reason() == ESP_RST_POWERON)
                {
                nvm_parameter_read(NVM_DATA,HIGH_BATT_CHG_FLG,read_len_from_nvm_idf(HIGH_BATT_CHG_FLG, NVM_DATA),(uint8_t*)&high_batt_flg);
                }
                else
                {
                  high_batt_flg=rtc_high_chrg;
                }
                if(high_batt_flg == 1 && charger_state != CHARGE_CONNECTED)
                {
                    color_patrn_confg();
                    uint32_t rem_notify = 0;
                    rem_notify = 1 << REM_BAT_BIT;
                    rtc_swb_ntfy=1 << REM_BAT_BIT;
                    nvm_parameter_write(NVM_DATA,SWB_NOTIFY_STS,read_len_from_nvm_idf(SWB_NOTIFY_STS, NVM_DATA),(uint8_t*)&rem_notify);
                   //nvm_commit(NVM_DATA);
                    Con_notify_sts((uint8_t*)&rem_notify,CON_NOTIFY_STS,sizeof(rem_notify),0,NOTIFY,0);;
                    if(pairing_mode_enable == 0)
                    {
                         if (battery_led_not!=0)
                            pattern((battery_led_not & 0xFF) ,((battery_led_not>>8)&0xFF),((battery_led_not>>16)&0xFF),((battery_led_not>>32)&0x03),((battery_led_not>>40)&0xFF),((battery_led_not>>24)&0xFF),0);
                        else   pattern(0,255,0,BREATHE_PATTERN,2,25,0);
                    }
                    high_batt_flg = 0;
                    nvm_parameter_write(NVM_DATA,HIGH_BATT_CHG_FLG,read_len_from_nvm_idf(HIGH_BATT_CHG_FLG, NVM_DATA),(uint8_t*)&high_batt_flg);
                    rtc_high_chrg=high_batt_flg;
                }
            }
            break;
        case NORM_TO_FUNC_LOW_BTRY_DTD:
            {  
            
               esp_rtc_time_sync();
             color_patrn_confg();
                uint32_t rem_notify = 0;
                rem_notify = 1 << REM_LOW_BAT_BIT;
                rtc_swb_ntfy=1 << REM_LOW_BAT_BIT;
                nvm_parameter_write(NVM_DATA,SWB_NOTIFY_STS,read_len_from_nvm_idf(SWB_NOTIFY_STS, NVM_DATA),(uint8_t*)&rem_notify);
                //nvm_commit(NVM_DATA);
                Con_notify_sts((uint8_t*)&rem_notify,CON_NOTIFY_STS,sizeof(rem_notify),0,NOTIFY,0);
                if (battery_low_led_not!=0)
                   pattern((battery_low_led_not & 0xFF) ,((battery_low_led_not>>8)&0xFF),((battery_low_led_not>>16)&0xFF),((battery_low_led_not>>32)&0x03),((battery_low_led_not>>40)&0xFF),((battery_low_led_not>>24)&0xFF),1);
                else pattern(255,0,0,CIRCULAR_PATTERN,6,75,1);
                uint8_t high_batt_flg = 0;
                if(esp_reset_reason()==ESP_RST_BROWNOUT|| esp_reset_reason() == ESP_RST_POWERON)
                {
                nvm_parameter_read(NVM_DATA,HIGH_BATT_CHG_FLG,read_len_from_nvm_idf(HIGH_BATT_CHG_FLG, NVM_DATA),(uint8_t*)&high_batt_flg);
                }
                else
                {
                  high_batt_flg=rtc_high_chrg;
                }
                if(high_batt_flg ==1)
                {
                    high_batt_flg = 0;
                    nvm_parameter_write(NVM_DATA,HIGH_BATT_CHG_FLG,read_len_from_nvm_idf(HIGH_BATT_CHG_FLG, NVM_DATA),(uint8_t*)&high_batt_flg);
                    rtc_high_chrg=high_batt_flg;
                }
            }
            break;
        case  FUNC_TO_NON_FUNC_LOW_BTRY_DTD:
            {   
               
               color_patrn_confg();
                uint32_t rem_notify = 0;
                rem_notify = 1 << REM_LOW_BAT_BIT;
                rtc_swb_ntfy=1 << REM_LOW_BAT_BIT;
                nvm_parameter_write(NVM_DATA,SWB_NOTIFY_STS,read_len_from_nvm_idf(SWB_NOTIFY_STS, NVM_DATA),(uint8_t*)&rem_notify);
                //nvm_commit(NVM_DATA);
                Con_notify_sts((uint8_t*)&rem_notify,CON_NOTIFY_STS,sizeof(rem_notify),0,NOTIFY,0);
                printf("lw btry");
                if (battery_low_led_not!=0)
                   pattern((battery_low_led_not & 0xFF) ,((battery_low_led_not>>8)&0xFF),((battery_low_led_not>>16)&0xFF),((battery_low_led_not>>32)&0x03),((battery_low_led_not>>40)&0xFF),((battery_low_led_not>>24)&0xFF),1);
                else pattern(255,0,0,CIRCULAR_PATTERN,6,75,1);
                os_timer_update_config(&deep_sleep_nf_handle,5000,0);
                uint8_t high_batt_flg = 0;
                if(esp_reset_reason()==ESP_RST_BROWNOUT|| esp_reset_reason() == ESP_RST_POWERON)
                {
                nvm_parameter_read(NVM_DATA,HIGH_BATT_CHG_FLG,read_len_from_nvm_idf(HIGH_BATT_CHG_FLG, NVM_DATA),(uint8_t*)&high_batt_flg);
                }
                else
                {
                  high_batt_flg=rtc_high_chrg;
                }
                if(high_batt_flg ==1)
                {
                    high_batt_flg = 0;
                    nvm_parameter_write(NVM_DATA,HIGH_BATT_CHG_FLG,read_len_from_nvm_idf(HIGH_BATT_CHG_FLG, NVM_DATA),(uint8_t*)&high_batt_flg);
                    rtc_high_chrg=high_batt_flg;
                }
                nvm_commit(NVM_DATA);
            }
            break;
        case FRESH_NES_TMR_EXPRY:
            {
                if(comucatn_fsm_state == CONECTIVITY_ON_STATE)
                {
                    os_timer_stop(&connectivity_on_state_tmr,0);
                    comucatn_fsm_state = IDLE_EVENTS_PROCESING_STATE;
                }

                if((((usr_prms_rec.en_dis_alert_nofi & (1<<FRESHNESS_ENDIS_BIT))>>FRESHNESS_ENDIS_BIT)==1))
                {   
                    if (((usr_prms_rec.en_dis_alert_nofi & (1<<CNST_GLW_ENDIS_BIT))>>CNST_GLW_ENDIS_BIT)==1)
                    {
                    const_glow_off();
                    }
                    uint32_t rem_notify = 0;
                    rem_notify = 1 << REM_FRESHNESS_BIT;
                    rtc_swb_ntfy= 1<<REM_FRESHNESS_BIT;
                    nvm_parameter_write(NVM_DATA,SWB_NOTIFY_STS,read_len_from_nvm_idf(SWB_NOTIFY_STS, NVM_DATA),(uint8_t*)&rem_notify);
                    //nvm_commit(NVM_DATA);
                    Con_notify_sts((uint8_t*)&rem_notify,CON_NOTIFY_STS,sizeof(rem_notify),0,NOTIFY,0);
                    color_patrn_confg();
                    if((usr_prms_rec.en_dis_alert_nofi & (1<<LED_ENDIS_BIT))){
                        //pattern(255,0,255,BREATHE_PATTERN,1,25,0); //purple
                        if (freshness_led_not !=0)
                            pattern((freshness_led_not & 0xFF) ,((freshness_led_not>>8)&0xFF),((freshness_led_not>>16)&0xFF),((freshness_led_not>>32)&0x03),((freshness_led_not>>40)&0xFF),((freshness_led_not>>24)&0xFF),0);
                        else pattern(255,0,255,CIRCULAR_PATTERN,8,75,0); 
                    }
                }
            
            }
            break;
        case SNZ_TMR_EXPRY:
            {
                if(comucatn_fsm_state == CONECTIVITY_ON_STATE)
                {
                    os_timer_stop(&connectivity_on_state_tmr,0);
                    comucatn_fsm_state = IDLE_EVENTS_PROCESING_STATE;
                }
                if((((usr_prms_rec.en_dis_alert_nofi & (1<<SNOOZE_ENDIS_BIT))>>SNOOZE_ENDIS_BIT)==1))
                {   
                    if (((usr_prms_rec.en_dis_alert_nofi & (1<<CNST_GLW_ENDIS_BIT))>>CNST_GLW_ENDIS_BIT)==1)
                    {
                    const_glow_off();
                    }
                    color_patrn_confg();
                    uint32_t rem_notify = 0;
                    rem_notify = 1 << REM_POSTPONE_BIT;
                    rtc_swb_ntfy = 1<<REM_POSTPONE_BIT;
                    nvm_parameter_write(NVM_DATA,SWB_NOTIFY_STS,read_len_from_nvm_idf(SWB_NOTIFY_STS, NVM_DATA),(uint8_t*)&rem_notify);
                    //nvm_commit(NVM_DATA);
                    Con_notify_sts((uint8_t*)&rem_notify,CON_NOTIFY_STS,sizeof(rem_notify),0,NOTIFY,0);
                    if((usr_prms_rec.en_dis_alert_nofi & (1<<LED_ENDIS_BIT)))
                    {
                        if (snz_led_not !=0)
                            pattern((snz_led_not & 0xFF),((snz_led_not>>8)&0xFF),((snz_led_not>>16)&0xFF),((snz_led_not>>32)&0x03),((snz_led_not>>40)&0xFF),((snz_led_not>>24)&0xFF),0); //yellow
                        else pattern(30,255,5,CIRCULAR_PATTERN,5,100,0);  
                    }
                }
                
            }
            break;

        case PRDIC_TMR_EXP:
            send_periodic_data_swb();
            break;
        case TIME_RESYNCED:
        case TIME_SYNC_RES:
        case TIME_OUT_OF_SYNC:
        case CONNECTIVITY_YES:
        case CONNECTIVITY_NO:
        case NVM_COMMIT_EVENT:
            common_event_hdlr(idle_state_event);
            break;
        case CHARGER_ERROR:
        {
                uint32_t chrg_error = (idle_state_event->pld.pld_data);
                nvm_parameter_write(NVM_DATA,SWB_NOTIFY_STS,read_len_from_nvm_idf(SWB_NOTIFY_STS, NVM_DATA),(uint8_t*)& chrg_error);
                Con_notify_sts((uint8_t*)&chrg_error,CON_NOTIFY_STS,sizeof(chrg_error),0,NOTIFY,0);
                if(error_detect_led_not !=0)
                 pattern((error_detect_led_not & 0xFF) ,((error_detect_led_not>>8)&0xFF),((error_detect_led_not>>16)&0xFF),((error_detect_led_not>>32)&0x03),((error_detect_led_not>>40)&0xFF),((error_detect_led_not>>24)&0xFF),0);
                else
                pattern(255,0,0,BREATHE_PATTERN,2,25,0);
                
        }
        break;
        case MEAS_CMPLTD:
            {
                os_timer_stop(&read_timer_hndl,0);
                curr_volume = (idle_state_event->pld.pld_data);
                pre_volume = curr_volume;
                uint8_t no_bt=1;
                rtc_no_bt =no_bt;
                nvm_parameter_write(NVM_DATA,NVM_NO_BTL_DET,read_len_from_nvm_idf(NVM_NO_BTL_DET,NVM_DATA),(uint8_t*)&no_bt);
                ESP_LOGW(TAG_SWB,"no_btl pr vl updtd to %u ",pre_volume);
                nvm_parameter_write(NVM_DATA,NVM_SWB_PRE_VOLUME,read_len_from_nvm_idf(NVM_SWB_PRE_VOLUME, NVM_DATA),(uint8_t*)&pre_volume);
                if(slp_state!=NO_SLP_PROCESS)
                {
                    queue_event_send(CTRLR_THREAD,PEND_SLEP_REQ,NULL,0,IPC_THREAD_CONTEXT,PLD_NOT_PRESENT,IPC_PLD_FREE_NOT_REQ,controller_queue);
                }
                break;
            }
        
        case DEV_PWR_ON:
        case FIRST_TIME_MEASURE:
        case INACTIVITY_INTRP_DEDUCTN_FAIL:
        case EMT_RECAL_SCS:
        case EMT_RECAL_FAIL:
        case FUL_RECAL_SCS:
        case FUL_RECAL_FAIL:
        case MEAS_TIMER_EXPIRY:
        case LODCL_DATA_ERROR:
        case NO_BOTTLE_MEASURE_CHECK:
        case LDCL_OR_ADXL_RECOVERY:
        case SELF_RECAL_REQ:
        default:
            ESP_LOGW(TAG_SWB,"IDL rcvd evnt=%d",idle_state_event->event);
            break;
    }
}
void usg_state_hdlr(controller_event_info* usg_state_event)
{
    ESP_LOGW(TAG_SWB,"usg_ste_evnt rcvd evnt=%d",usg_state_event->event);
    switch (usg_state_event->event)
    {
        case ACT_INTR:
            {
                uint8_t reg_data=i2c_read_reg(ADXL345_SENSOR_ADDR,ADXL345_REG_INT_SOURCE);
                ESP_LOGW(TAG_SWB,"act_intr_usg %x\n",reg_data);
                ldcl_func[ldcl_cur_ste](ACT);
                break;
            }

        case INACT_INTR:
            {
                //Stop the Inactivity interrupt timeout timer 
                int angle = get_tilt_angle();
                uint8_t msrng_reg =0;
                uint8_t no_bt=0;
                uint8_t reg_data=i2c_read_reg(ADXL345_SENSOR_ADDR,ADXL345_REG_INT_SOURCE);
                ESP_LOGI(TAG_SWB,"inact_intr_usg %x\n",reg_data);
                if(read_time_sync_status()){
                consum_stop_time=get_time();
                }
                rtc_cnsmptn_stp_time= consum_stop_time;
                nvm_parameter_write(NVM_DATA,NVM_CONSUMP_STOP_TIME,read_len_from_nvm_idf(NVM_CONSUMP_STOP_TIME, NVM_DATA),(uint8_t*)&consum_stop_time);
                //STORE_RTC_RAM
                if(esp_reset_reason()==ESP_RST_BROWNOUT|| esp_reset_reason() == ESP_RST_POWERON)
                {
                 nvm_parameter_read(NVM_DATA,NVM_CONSUMP_STRT_TIME,read_len_from_nvm_idf(NVM_CONSUMP_STRT_TIME, NVM_DATA),(uint8_t*)&consum_strt_time);
                //SLOW_RAM for consumption strt time 
                nvm_parameter_read(NVM_DATA,NVM_MSRNG_ACT_FLG,read_len_from_nvm_idf(NVM_MSRNG_ACT_FLG,NVM_DATA),(uint8_t*)&msrng_reg);
                //SLOW_RAM for measuring act flag 
                nvm_parameter_read(NVM_DATA,NVM_NO_BTL_DET,read_len_from_nvm_idf(NVM_NO_BTL_DET,NVM_DATA),(uint8_t*)&no_bt); 
                }
                else
                {
                no_bt= rtc_no_bt;
                consum_strt_time =rtc_cnsmptn_strt_time;
                msrng_reg = rtc_mrgng_reg;
                }
                last_cons_dur = (consum_stop_time - consum_strt_time);
                ESP_LOGW(TAG_SWB,"cnsm_strt_tim %ld cnsm_stp_tm %ld ang%d lst_cns_dur %d  vld_drnk_tm %d",consum_strt_time,consum_stop_time,angle,last_cons_dur,valid_drink_time);
                ldcl_func[ldcl_cur_ste](INACT);
                if(last_cons_dur >= INACT_TIME)
                {
                    last_cons_dur=last_cons_dur-INACT_TIME;
                }
                //last_cons_dur = (consum_stop_time - consum_strt_time);
                //if(angle <  CUT_IN_ANGLE) //expected to be a valid angle , standalone HW have issues need to fix
                uint8_t recal_sts=0;
                nvm_parameter_read(NVM_DATA,NVM_RECAL_SCS_FLG,read_len_from_nvm_idf(NVM_RECAL_SCS_FLG,NVM_DATA),(uint8_t*)&recal_sts);

                if(recal_sts)
                {
                    if(last_cons_dur > valid_drink_time) // need to check valid drink duration 
                    {
                        ESP_LOGI(TAG_SWB,"cnsm dr > drnk tm ");
                        os_timer_update_config(&msrmt_timer_hndl,MSRMNT_DUR,0);

                        swb_curr_state = MSRNG_STATE;

                    }
                    else
                    {
                        if(msrng_reg==1)
                        {
                            os_timer_update_config(&msrmt_timer_hndl,MSRMNT_DUR,0);
                            uint8_t msrng_reg =0;
                            rtc_mrgng_reg= msrng_reg;
                            nvm_parameter_write(NVM_DATA,NVM_MSRNG_ACT_FLG,read_len_from_nvm_idf(NVM_MSRNG_ACT_FLG,NVM_DATA),(uint8_t*)&msrng_reg);
                            swb_curr_state = MSRNG_STATE;
                        }
                        else if(no_bt==1)
                        {
                            os_timer_update_config(&msrmt_timer_hndl,MSRMNT_DUR,0);
                            uint8_t no_bt=0;
                            rtc_no_bt =no_bt;
                            nvm_parameter_write(NVM_DATA,NVM_NO_BTL_DET,read_len_from_nvm_idf(NVM_NO_BTL_DET,NVM_DATA),(uint8_t*)&no_bt);
                            swb_curr_state = MSRNG_STATE;

                        }
                        else
                        {
                            swb_curr_state = IDLE_STATE;
                        }
                    }
                }
                else
                {
                    ESP_LOGI(TAG_SWB,"rcl nt don");
                    swb_curr_state = CAL_STATE;
                }
#if 0
                // it was commanded based on the periodic sync up 
                uint32_t rem_notify =0;
                nvm_parameter_read(NVM_DATA,SWB_NOTIFY_STS,read_len_from_nvm_idf(SWB_NOTIFY_STS, NVM_DATA),(uint8_t*)&rem_notify);
                if(rem_notify &(1<< REM_INVALID_BIT))
                {
                    Con_notify_sts((uint8_t*)&rem_notify,CON_NOTIFY_STS,sizeof(rem_notify),0,NOTIFY,0);

                }
#endif

#if 0
                else
                {
                    flag.invld_postion = 1;
                    uint16_t rem_notify = 0;
                    rem_notify = 1 << REM_INVALID_BIT;
                    nvm_parameter_write(NVM_DATA,SWB_NOTIFY_STS,read_len_from_nvm_idf(SWB_NOTIFY_STS, NVM_DATA),(uint8_t*)&rem_notify);
                    nvm_commit(NVM_DATA);
                    Con_notify_sts((uint8_t*)&rem_notify,CON_NOTIFY_STS,sizeof(rem_notify),0,NOTIFY,0);
                    flag.invld_postion=0;
                    notify_sts.invalid_pos=0;

                    //queue_event_send(UI_NTFY_FSM,INVALID_POS,NULL,0,IPC_THREAD_CONTEXT,PLD_NOT_PRESENT,IPC_PLD_FREE_NOT_REQ,notify_queue);
                    swb_curr_state = IDLE_STATE;

                }
#endif
                /*if(dev_in_sleep_mode!=0) //TBD
                  {
                  data_rcv_in_sleep_mode_check();
                  }*/
                if(error_flg == 1)
                {
                    adxl_curr_state = ADXL_ERROR_STATE;
                }
                else
                {
                    adxl_curr_state = ADXL_IDLE_STATE;
                }
            }
            break;
        case SHUT_DWN_EVNT:
            {

                uint32_t rem_notify = 0;
                rem_notify = 1 << REM_SHT_DWN;
                rtc_swb_ntfy = 1<< REM_SHT_DWN;
                nvm_parameter_write(NVM_DATA,SWB_NOTIFY_STS,read_len_from_nvm_idf(SWB_NOTIFY_STS, NVM_DATA),(uint8_t*)&rem_notify);
                //nvm_commit(NVM_DATA);
                Con_notify_sts((uint8_t*)&rem_notify,CON_NOTIFY_STS,sizeof(rem_notify),0,NOTIFY,0);
                ESP_LOGW(TAG_SWB,"sht_dwn_strt");
                deep_slp_entered=1;
                rtc_dp_slp=deep_slp_entered;
                nvm_parameter_write(NVM_DATA,NVM_DEEP_SLEEP_ENTERED,read_len_from_nvm_idf(NVM_DEEP_SLEEP_ENTERED,NVM_DATA),(uint8_t*)&deep_slp_entered);
                //nvm_commit(NVM_DATA);
                swb_curr_state=CONTAINER_PWR_OFF_STATE;
                dimmer_RGB_off();
               //portDISABLE_INTERRUPTS();
                //esp_sleep_enable_ext0_wakeup(CHARGER_PIN,0);
                esp_sleep_enable_ext1_wakeup(1ULL<<AND_PIN,0);
                 hibernate();
                 gpio_set_level(PSHOLD_PIN, 0);
                get_wakeup_source(NO_SLEEP);
            }
            break;
        case RECAL_REQ:
            {
                //inform the user that device is in usage , place the bottle in the flat surface and reinit the cal process
               ESP_LOGW(TAG_SWB,"rcl rq usg");
               // os_timer_update_config(&read_timer_hndl,READ_DUR,0);
                recal_req_msg(usg_state_event);
                tran.trans_id=  (*(uint8_t *)usg_state_event->pld.pld_ptr);
                tran.intf =*(uint8_t *)(usg_state_event->pld.pld_ptr+1); 
                
            }
            break;
        case SLP_REQ_TMR_EXPRY:
            {
                //inform the user that device goes to sleep mode after the usage process
                slp_state=SLP_ENTERED;
                rtc_us_cnfg_slp_state= slp_state;
                nvm_parameter_write(NVM_DATA,USER_CONFIG_SLP_STATE,read_len_from_nvm_idf(USER_CONFIG_SLP_STATE,NVM_DATA),(uint8_t*)&slp_state);
                //nvm_commit(NVM_DATA);
                //SLOW_RAM need to change
                //Once low battery deducted get this from the RTC RAM and commit it in NVM storage
                ESP_LOGW(TAG_SWB,"slp_rq_rcvd_usg_ste %d",usg_state_event->event);
            }
            break;
        case CHARGE_STS:
            {
                os_timer_update_config(&charge_tmr_hlr,charge_process_time,0);
                break;
            }
        case INACTIVITY_INTRP_DEDUCTN_FAIL:
            {
                
                uint32_t rem_notify =0;
                rem_notify = 1 << REM_ADXL_ERR;
                nvm_parameter_write(NVM_DATA,SWB_NOTIFY_STS,read_len_from_nvm_idf(SWB_NOTIFY_STS, NVM_DATA),(uint8_t*)&rem_notify);
                rtc_swb_ntfy = 1 << REM_ADXL_ERR;
                   Con_notify_sts((uint8_t*)&rem_notify,CON_NOTIFY_STS,sizeof(rem_notify),0,NOTIFY,0);
                    if (((usr_prms_rec.en_dis_alert_nofi & (1<<CNST_GLW_ENDIS_BIT))>>CNST_GLW_ENDIS_BIT)==1)
                       {
                        const_glow_off();
                        }
                    if (error_detect_led_not !=0)
                   pattern((error_detect_led_not & 0xFF) ,((error_detect_led_not>>8)&0xFF),((error_detect_led_not>>16)&0xFF),((error_detect_led_not>>32)&0x03),((error_detect_led_not>>40)&0xFF),((error_detect_led_not>>24)&0xFF),0);
                   else pattern(255,0,0,BREATHE_PATTERN,3,75,0);
                 


            }
            break;
         case NORM_TO_HIGH_BTRY_VOLT_DTD:
            {
                uint8_t high_batt_flg = 0;
                if(esp_reset_reason()==ESP_RST_BROWNOUT|| esp_reset_reason() == ESP_RST_POWERON)
                {
                nvm_parameter_read(NVM_DATA,HIGH_BATT_CHG_FLG,read_len_from_nvm_idf(HIGH_BATT_CHG_FLG, NVM_DATA),(uint8_t*)&high_batt_flg);
                }
                else
                {
                  high_batt_flg=rtc_high_chrg;
                }
                if(high_batt_flg == 1 && charger_state != CHARGE_CONNECTED)
                {
                    color_patrn_confg();
                    uint32_t rem_notify = 0;
                    rem_notify = 1 << REM_BAT_BIT;
                    rtc_swb_ntfy=1 << REM_BAT_BIT;
                    nvm_parameter_write(NVM_DATA,SWB_NOTIFY_STS,read_len_from_nvm_idf(SWB_NOTIFY_STS, NVM_DATA),(uint8_t*)&rem_notify);
                   //nvm_commit(NVM_DATA);
                    Con_notify_sts((uint8_t*)&rem_notify,CON_NOTIFY_STS,sizeof(rem_notify),0,NOTIFY,0);;
                    if(pairing_mode_enable == 0)
                    {
                         if (battery_led_not!=0)
                            pattern((battery_led_not & 0xFF) ,((battery_led_not>>8)&0xFF),((battery_led_not>>16)&0xFF),((battery_led_not>>32)&0x03),((battery_led_not>>40)&0xFF),((battery_led_not>>24)&0xFF),0);
                        else   pattern(0,255,0,BREATHE_PATTERN,2,25,0);
                    }
                    high_batt_flg = 0;
                    nvm_parameter_write(NVM_DATA,HIGH_BATT_CHG_FLG,read_len_from_nvm_idf(HIGH_BATT_CHG_FLG, NVM_DATA),(uint8_t*)&high_batt_flg);
                    rtc_high_chrg=high_batt_flg;
                }
            }
            break;
        case NORM_TO_FUNC_LOW_BTRY_DTD:
            {  
            
               esp_rtc_time_sync();
             color_patrn_confg();
                uint32_t rem_notify = 0;
                rem_notify = 1 << REM_LOW_BAT_BIT;
                rtc_swb_ntfy=1 << REM_LOW_BAT_BIT;
                nvm_parameter_write(NVM_DATA,SWB_NOTIFY_STS,read_len_from_nvm_idf(SWB_NOTIFY_STS, NVM_DATA),(uint8_t*)&rem_notify);
                //nvm_commit(NVM_DATA);
                Con_notify_sts((uint8_t*)&rem_notify,CON_NOTIFY_STS,sizeof(rem_notify),0,NOTIFY,0);
                if (battery_low_led_not!=0)
                   pattern((battery_low_led_not & 0xFF) ,((battery_low_led_not>>8)&0xFF),((battery_low_led_not>>16)&0xFF),((battery_low_led_not>>32)&0x03),((battery_low_led_not>>40)&0xFF),((battery_low_led_not>>24)&0xFF),1);
                else pattern(255,0,0,CIRCULAR_PATTERN,6,75,1);
                uint8_t high_batt_flg = 0;
                if(esp_reset_reason()==ESP_RST_BROWNOUT|| esp_reset_reason() == ESP_RST_POWERON)
                {
                nvm_parameter_read(NVM_DATA,HIGH_BATT_CHG_FLG,read_len_from_nvm_idf(HIGH_BATT_CHG_FLG, NVM_DATA),(uint8_t*)&high_batt_flg);
                }
                else
                {
                  high_batt_flg=rtc_high_chrg;
                }
                if(high_batt_flg ==1)
                {
                    high_batt_flg = 0;
                    nvm_parameter_write(NVM_DATA,HIGH_BATT_CHG_FLG,read_len_from_nvm_idf(HIGH_BATT_CHG_FLG, NVM_DATA),(uint8_t*)&high_batt_flg);
                    rtc_high_chrg=high_batt_flg;
                }
            }
            break;
        case  FUNC_TO_NON_FUNC_LOW_BTRY_DTD:
            {   
               
               color_patrn_confg();
                uint32_t rem_notify = 0;
                rem_notify = 1 << REM_LOW_BAT_BIT;
                rtc_swb_ntfy=1 << REM_LOW_BAT_BIT;
                nvm_parameter_write(NVM_DATA,SWB_NOTIFY_STS,read_len_from_nvm_idf(SWB_NOTIFY_STS, NVM_DATA),(uint8_t*)&rem_notify);
                //nvm_commit(NVM_DATA);
                Con_notify_sts((uint8_t*)&rem_notify,CON_NOTIFY_STS,sizeof(rem_notify),0,NOTIFY,0);
                printf("lw btry");
                if (battery_low_led_not!=0)
                   pattern((battery_low_led_not & 0xFF) ,((battery_low_led_not>>8)&0xFF),((battery_low_led_not>>16)&0xFF),((battery_low_led_not>>32)&0x03),((battery_low_led_not>>40)&0xFF),((battery_low_led_not>>24)&0xFF),1);
                else pattern(255,0,0,CIRCULAR_PATTERN,6,75,1);
                os_timer_update_config(&deep_sleep_nf_handle,5000,0);
                uint8_t high_batt_flg = 0;
                if(esp_reset_reason()==ESP_RST_BROWNOUT|| esp_reset_reason() == ESP_RST_POWERON)
                {
                nvm_parameter_read(NVM_DATA,HIGH_BATT_CHG_FLG,read_len_from_nvm_idf(HIGH_BATT_CHG_FLG, NVM_DATA),(uint8_t*)&high_batt_flg);
                }
                else
                {
                  high_batt_flg=rtc_high_chrg;
                }
                if(high_batt_flg ==1)
                {
                    high_batt_flg = 0;
                    nvm_parameter_write(NVM_DATA,HIGH_BATT_CHG_FLG,read_len_from_nvm_idf(HIGH_BATT_CHG_FLG, NVM_DATA),(uint8_t*)&high_batt_flg);
                    rtc_high_chrg=high_batt_flg;
                }
                nvm_commit(NVM_DATA);
            }
            break;
        case PRDIC_TMR_EXP:
            send_periodic_data_swb();
            break;
        case FRESH_NES_TMR_EXPRY:
            {
                if((((usr_prms_rec.en_dis_alert_nofi & (1<<FRESHNESS_ENDIS_BIT))>>FRESHNESS_ENDIS_BIT)==1))
                {
                    if (((usr_prms_rec.en_dis_alert_nofi & (1<<CNST_GLW_ENDIS_BIT))>>CNST_GLW_ENDIS_BIT)==1)
                    {
                    const_glow_off();
                    }
                    uint32_t rem_notify = 0;
                    rem_notify = 1 << REM_FRESHNESS_BIT;
                    rtc_swb_ntfy = 1<<REM_FRESHNESS_BIT;
                    nvm_parameter_write(NVM_DATA,SWB_NOTIFY_STS,read_len_from_nvm_idf(SWB_NOTIFY_STS, NVM_DATA),(uint8_t*)&rem_notify);
                    //nvm_commit(NVM_DATA);
                    Con_notify_sts((uint8_t*)&rem_notify,CON_NOTIFY_STS,sizeof(rem_notify),0,NOTIFY,0);
                    color_patrn_confg();
                    if((usr_prms_rec.en_dis_alert_nofi & (1<<LED_ENDIS_BIT))){
                        //pattern(255,0,255,BREATHE_PATTERN,1,25,0); //purple
                        if (freshness_led_not !=0)
                            pattern((freshness_led_not & 0xFF) ,((freshness_led_not>>8)&0xFF),((freshness_led_not>>16)&0xFF),((freshness_led_not>>32)&0x03),((freshness_led_not>>40)&0xFF),((freshness_led_not>>24)&0xFF),0);
                        else pattern(255,0,255,CIRCULAR_PATTERN,8,75,0); 
                    }
                }
                             
                
            }
            break;
        case TIME_RESYNCED:
        case TIME_SYNC_RES:
        case TIME_OUT_OF_SYNC:
        case CONNECTIVITY_YES:
        case CONNECTIVITY_NO:
        case NVM_COMMIT_EVENT:
            common_event_hdlr(usg_state_event);
            break;
        case CHARGER_ERROR:
        {
                uint32_t chrg_error = (usg_state_event->pld.pld_data);
                nvm_parameter_write(NVM_DATA,SWB_NOTIFY_STS,read_len_from_nvm_idf(SWB_NOTIFY_STS, NVM_DATA),(uint8_t*)& chrg_error);
                Con_notify_sts((uint8_t*)&chrg_error,CON_NOTIFY_STS,sizeof(chrg_error),0,NOTIFY,0);
                if(error_detect_led_not !=0)
                 pattern((error_detect_led_not & 0xFF) ,((error_detect_led_not>>8)&0xFF),((error_detect_led_not>>16)&0xFF),((error_detect_led_not>>32)&0x03),((error_detect_led_not>>40)&0xFF),((error_detect_led_not>>24)&0xFF),0);
                else
                pattern(255,0,0,BREATHE_PATTERN,2,25,0);
                
        }
        break;
        case DEV_PWR_ON:
        case MEAS_CMPLTD:
            {
                if(first_time_msu_flag == 1)
                {
                    os_timer_stop(&read_timer_hndl,0);
                    ldcl_func[ldcl_cur_ste](MS_CMPLTD);
                    first_time_msu_flag=0;
                }
            }
            break;
        case FIRST_TIME_MEASURE:
            {
                first_time_msu_flag = 1;
                os_timer_update_config(&read_timer_hndl,READ_DUR,0);
                ldcl_func[ldcl_cur_ste](DATA_READ_REQ);
                break;
             }
        
        case EMT_RECAL_SCS:
        case EMT_RECAL_FAIL:
        case FUL_RECAL_SCS:
        case FUL_RECAL_FAIL:
        case PEND_SLEP_REQ:
            break;
        case LODCL_DATA_ERROR:
            {
                printf("\n\t\t ACT RCVD usg STE\t\n");
                //notify the user that data not valid if needed they can do a self recalibration
                uint32_t msr_error = (usg_state_event->pld.pld_data);
                rtc_swb_ntfy|= msr_error;
                nvm_parameter_write(NVM_DATA,SWB_NOTIFY_STS,read_len_from_nvm_idf(SWB_NOTIFY_STS, NVM_DATA),(uint8_t*)&msr_error);
                Con_notify_sts((uint8_t*)&msr_error,CON_NOTIFY_STS,sizeof(msr_error),0,NOTIFY,0);
                if(error_detect_led_not !=0)
                    pattern((error_detect_led_not & 0xFF) ,((error_detect_led_not>>8)&0xFF),((error_detect_led_not>>16)&0xFF),((error_detect_led_not>>32)&0x03),((error_detect_led_not>>40)&0xFF),((error_detect_led_not>>24)&0xFF),0);
                else
                    pattern(255,0,0,BREATHE_PATTERN,2,25,0);

                //swb_curr_state=IDLE_STATE;
            }
        case NO_BOTTLE_MEASURE_CHECK:
            break;
        case LDCL_OR_ADXL_RECOVERY:
        case SLP_WKE_UP_TMR_EXPRY:
        case MEAS_TIMER_EXPIRY:
        case ACTIVITY_INTRP_DEDUCTN_FAIL:
        case RMNDR_TMR_EXPRY:
        case SNZ_TMR_EXPRY:
        case SELF_RECAL_REQ:
        default:
            ESP_LOGW(TAG_SWB,"USG rcvd evnt=%d",usg_state_event->event);
            break;
    }
}
void measuring_state_hdlr(controller_event_info* msrng_state_event)
{
    ESP_LOGW(TAG_SWB,"msrng_ste_evnt rcvd evnt=%d",msrng_state_event->event);
    switch (msrng_state_event->event)
    {
        case ACT_INTR:
            {
                i2c_read_reg(ADXL345_SENSOR_ADDR,ADXL345_REG_INT_SOURCE);
                os_timer_stop(&msrmt_timer_hndl,0);
                if(read_time_sync_status())
                {
                consum_strt_time=get_time();
                }
                rtc_cnsmptn_strt_time=consum_strt_time;
                nvm_parameter_write(NVM_DATA,NVM_CONSUMP_STRT_TIME,read_len_from_nvm_idf(NVM_CONSUMP_STRT_TIME, NVM_DATA),(uint8_t*)&consum_strt_time);
                //STORE_RTC_RAM
                uint8_t msrng_reg =1;
                rtc_mrgng_reg=msrng_reg;
                nvm_parameter_write(NVM_DATA,NVM_MSRNG_ACT_FLG,read_len_from_nvm_idf(NVM_MSRNG_ACT_FLG,NVM_DATA),(uint8_t*)&msrng_reg);

                ESP_LOGW(TAG_SWB,"act_in_ms_cnstrt_tim %ld",consum_strt_time);
                ldcl_func[ldcl_cur_ste](ACT);
                swb_curr_state = USG_STATE;
            }
            break;
        case INACT_INTR:
            {
                uint8_t reg_data=i2c_read_reg(ADXL345_SENSOR_ADDR,ADXL345_REG_INT_SOURCE);
                ESP_LOGW(TAG_SWB,"inact_intr_ms %x\n",reg_data);
            }
            break;

        case MEAS_CMPLTD:
            {
                os_timer_stop(&read_timer_hndl,0);
                s_refill_sts *refil_resp;
                uint8_t freshness_expired=0;
                refil_resp=custom_os_malloc(sizeof(s_refill_sts));
                //curr_volume = (int32_t)msrng_state_event->pld.pld_data;
                curr_volume = (msrng_state_event->pld.pld_data);
                nvm_parameter_read(NVM_DATA,NVM_SWB_PRE_VOLUME,read_len_from_nvm_idf(NVM_SWB_PRE_VOLUME, NVM_DATA),(uint8_t*)&pre_volume);
                ESP_LOGE(TAG_SWB,"pr_vl %d  cr_vl%d",pre_volume,curr_volume);
                ESP_LOGW(TAG_SWB,"dt_frm_ld_drv %d",msrng_state_event->pld.pld_data);
                if(curr_volume<= MAX_BOTTLE_VOLM + 10)
                {
                    if (curr_volume <= MIN_BOTTLE_VOLM)
                    {
                        curr_volume = 0; //TBD  NNNEEED TO CHECK
                    }
                    if((pre_volume < (curr_volume- MIN_THRSLD))&&(curr_volume>=20))//refill chk minmum //TBD need to handle the timer based action - if that timer expired then if that state reamins greater then device have to send the refill msg to app
                    {
                        if(flag.refil_flag==1)  //to check water is used or not//TBD:NVM need or not
                        {
                            flag.refil_flag=0;
                            refil_resp->refill_cmd= 1;
                            ESP_LOGE(TAG_SWB," if con""pre_vl %d  cr_vl%d ",pre_volume,curr_volume);
                            refill_con_sts_set_response((uint8_t *)&refil_resp,REFILL_CON_STS,sizeof(s_refill_sts),0,NOTIFY,0);
                        }
                        else{

                            //refil_resp->refill_cmd= (refil_resp->refill_cmd|(1 <<0));// refilled or not?
                            refil_resp->refill_cmd=1;
                            Refill_con_sts((uint8_t *)&refil_resp,REFILL_CON_STS,sizeof(s_refill_sts),0,NOTIFY,0); 
                            ESP_LOGE(TAG_SWB," els con ""pr_vl %d  cr_vl%d ",pre_volume,curr_volume);
                        }
                        if((usr_prms_rec.freshness_tmr_rem!=0)&&((usr_prms_rec.en_dis_alert_nofi & (1<<FRESHNESS_ENDIS_BIT))>>FRESHNESS_ENDIS_BIT))
                        {
                            frshns_timer_actions();
                        }
                        pre_volume = curr_volume;
                    }
                    else if((pre_volume- MIN_THRSLD) > curr_volume)// min water human will drink
                    {
                        if(esp_reset_reason()==ESP_RST_BROWNOUT|| esp_reset_reason() == ESP_RST_POWERON)
                        {
                        nvm_parameter_read(NVM_DATA,NVM_CONSUMP_STOP_TIME,read_len_from_nvm_idf(NVM_CONSUMP_STOP_TIME, NVM_DATA),(uint8_t*)&consum_stop_time);
                        }
                        else
                        {
                        
                        consum_stop_time =rtc_cnsmptn_stp_time;
                        }
                        cons_wtr_vol = pre_volume - curr_volume;
                        if(cons_wtr_vol > VLD_CONSUM_VOLM)
                        {
                            if(read_time_sync_status())
                            {
                            user_consumption_time=get_time();
                            }
                            cont_ses_data.cons_qty = cons_wtr_vol;
                            cont_ses_data.cons_time = consum_stop_time;
                            cont_ses_data.dur = last_cons_dur;
                            if( bottle_status  ==  1 && charger_state == CHARGE_DISCONNECTED)
                            {
                                write_data(&cont_ses_data,0);

                            }
                            send_data_to_app();
                            ESP_LOGW(TAG_SWB,"cnsmd_qty %d cnsm_tm %ld dur %d",cont_ses_data.cons_qty,cont_ses_data.cons_time,cont_ses_data.dur);
                            rtc_us_cnsmptn_time= user_consumption_time;
                            nvm_parameter_write(NVM_DATA,NVM_USER_CONSUMPTION_STRT_TIME,read_len_from_nvm_idf(NVM_USER_CONSUMPTION_STRT_TIME,NVM_DATA),(uint8_t*)&user_consumption_time);
                            if(esp_reset_reason()==ESP_RST_BROWNOUT|| esp_reset_reason() == ESP_RST_POWERON)
                            {
                            nvm_parameter_read(NVM_DATA,NVM_FRESHNESS_EXPIRED,read_len_from_nvm_idf(NVM_FRESHNESS_EXPIRED,NVM_DATA),(uint8_t*)&freshness_expired);
                            }
                            else
                            {
                            
                            freshness_expired= rtc_frsh_exp;
                            }
                            if((((usr_prms_rec.en_dis_alert_nofi & (1<<USG_ENDIS_BIT))>>USG_ENDIS_BIT)==1)&& usr_prms_rec.rem_type!=0 &&(freshness_expired!=1)&&(slp_state!=SLP_ENTERED))
                            {
                                if(usr_prms_rec.usage_remainder!=0)
                                {
                                     os_timer_update_config(&rmndr_tmr_hndl,usr_prms_rec.usage_remainder*MIN_TO_MILISEC,0); // update with user variable
                                    //os_timer_update_config(&rmndr_tmr_hndl,usr_prms_rec.usage_remainder*SEC_TO_MILLISEC,0); // update with user variable

                                    if(usr_prms_rec.snooze_interval!=0)
                                    {
                                        os_timer_stop(&snze_tmr_hndl,0);
                                    }
                                }
                            }
                        }
                        if(curr_volume < usr_prms_rec.refill_rem_underlvl)// please check before
                        {
                             if (((usr_prms_rec.en_dis_alert_nofi & (1<<CNST_GLW_ENDIS_BIT))>>CNST_GLW_ENDIS_BIT)==1)
                             {
                               const_glow_off();
                              }
                            if(((usr_prms_rec.en_dis_alert_nofi & (1<<REFILL_REM_ENDIS_BIT))>>REFILL_REM_ENDIS_BIT))
                            {   color_patrn_confg();
                                uint32_t rem_notify = 0;
                                rem_notify = 1 << REM_WATER_LVL_BIT;
                                rtc_swb_ntfy= 1 << REM_WATER_LVL_BIT;
                                nvm_parameter_write(NVM_DATA,SWB_NOTIFY_STS,read_len_from_nvm_idf(SWB_NOTIFY_STS, NVM_DATA),(uint8_t*)&rem_notify);
                                //nvm_commit(NVM_DATA);
                                ESP_LOGI(TAG_SWB,"the wtr lvl is lw ");
                                Con_notify_sts((uint8_t*)&rem_notify,CON_NOTIFY_STS,sizeof(rem_notify),0,NOTIFY,0);
                                ESP_LOGI(TAG_SWB,"the wtr lvl is ntfid ");
                                if (container_led_not !=0)

                                    pattern((container_led_not & 0xFF) ,((container_led_not>>8)&0xFF),((container_led_not>>16)&0xFF),((container_led_not>>32)&0x03),((container_led_not>>40)&0xFF),((container_led_not>>24)&0xFF),0);
                                else pattern(0,255,255,BREATHE_PATTERN,3,75,0);

                                //queue_event_send(UI_NTFY_FSM,WATER_LVL,NULL,0,IPC_THREAD_CONTEXT,PLD_NOT_PRESENT,IPC_PLD_FREE_NOT_REQ,notify_queue);
                            }
                            else
                            {
                                ESP_LOGW(TAG_SWB,"refl_rm_flg_disbld %d",flag.refill_rmdr_en_dis_flg);
                            }
                            
                        }
                        pre_volume = curr_volume;
                    }
                    else
                    {
                        pre_volume = curr_volume;
                        ESP_LOGW(TAG_SWB,"nt rf. nd nt cns'd nd hmn drnk <20 ml");
                    }
                    nvm_parameter_write(NVM_DATA,NVM_SWB_PRE_VOLUME,read_len_from_nvm_idf(NVM_SWB_PRE_VOLUME, NVM_DATA),(uint8_t*)&pre_volume);     
                    nvm_commit(NVM_DATA);
                    swb_curr_state = IDLE_STATE;
                    ldcl_func[ldcl_cur_ste](MS_CMPLTD);
                    //if(dev_in_sleep_mode)
                    if(slp_state!=NO_SLP_PROCESS)
                    {
                        queue_event_send(CTRLR_THREAD,PEND_SLEP_REQ,NULL,0,IPC_THREAD_CONTEXT,PLD_NOT_PRESENT,IPC_PLD_FREE_NOT_REQ,controller_queue);
                    }
                }
                else
                {
                    uint32_t msr_error = 1<<REM_LDCL_MS_HIGH_THRSH;
                    Con_notify_sts((uint8_t*)&msr_error,CON_NOTIFY_STS,sizeof(msr_error),0,NOTIFY,0);
#if 0
                    s_con_recal_resp con_recal_resp_3={0};
                    con_recal_resp_3.cal_ste=RECAL_NOT_COMPLED;
                    con_recal_resp_3.last_cal_cmd=0;
                    con_recal_resp_3.last_cal_cmd_sts=4;
                    memcpy(&recal_query,&con_recal_resp_3,sizeof(s_con_recal_resp)); 
                    recal_upd_val(&con_recal_resp_3);
                    Con_recal_req(0,CON_RECAL_REQ,sizeof(s_recal_query),0,NOTIFY,0);
                    swb_curr_state = CAL_STATE;
#endif
                    ldcl_cur_ste = LDCL_OFF_STATE;
                }

            }
            break;
        case FIRST_TIME_MEASURE:
            {
                // int angle = get_tilt_angle(); //need to tune the angle
                // if(angle <  CUT_IN_ANGLE) 
                {
                    //os_timer_update_config(&msrmt_timer_hndl,FIRST_TIME_MEASURE_DUR,0);
                    os_timer_update_config(&read_timer_hndl,READ_DUR,0);
                    ldcl_func[ldcl_cur_ste](DATA_READ_REQ);
                    //here also need to change this as only loadcell measure
                }
            }
            break;
        case SHUT_DWN_EVNT:
            {

                uint32_t rem_notify = 0;
                rem_notify = 1 << REM_SHT_DWN;
                rtc_swb_ntfy= 1<< REM_SHT_DWN;
                nvm_parameter_write(NVM_DATA,SWB_NOTIFY_STS,read_len_from_nvm_idf(SWB_NOTIFY_STS, NVM_DATA),(uint8_t*)&rem_notify);
                //nvm_commit(NVM_DATA);
                Con_notify_sts((uint8_t*)&rem_notify,CON_NOTIFY_STS,sizeof(rem_notify),0,NOTIFY,0);
                ESP_LOGW(TAG_SWB,"sht_dwn_strt");
                deep_slp_entered=1;
                rtc_dp_slp = deep_slp_entered;
                nvm_parameter_write(NVM_DATA,NVM_DEEP_SLEEP_ENTERED,read_len_from_nvm_idf(NVM_DEEP_SLEEP_ENTERED,NVM_DATA),(uint8_t*)&deep_slp_entered);
                //nvm_commit(NVM_DATA);
                swb_curr_state=CONTAINER_PWR_OFF_STATE;
                dimmer_RGB_off();
                //portDISABLE_INTERRUPTS();
                //esp_sleep_enable_ext0_wakeup(CHARGER_PIN,0);
                esp_sleep_enable_ext1_wakeup(1ULL<<AND_PIN,0);
                 hibernate();
                 gpio_set_level(PSHOLD_PIN, 0);
                get_wakeup_source(NO_SLEEP);
            }
            break;
        case RECAL_REQ:
            {
                //process the request and send the request to LDCL FSM
                //indicate the user that device is in measuring , once analytics data updated ask user to start the cal process
                //send the recalibration start indication to app
                //swb_curr_state=CAL_STATE;
                ESP_LOGW(TAG_SWB,"rcl rq msrng");
                //os_timer_update_config(&read_timer_hndl,READ_DUR,0);
                recal_req_msg(msrng_state_event);
                tran.trans_id=  (*(uint8_t *)msrng_state_event->pld.pld_ptr);
                tran.intf =*(uint8_t *)(msrng_state_event->pld.pld_ptr+1);
            }
            break;
        case MEAS_TIMER_EXPIRY:
            {
                //first time measure done 
                //load_cell_get_value_evnt(); //this will create the extra sessions 
                os_timer_update_config(&read_timer_hndl,READ_DUR,0);
                ldcl_func[ldcl_cur_ste](DATA_READ_REQ);
            }
            break;
        case SLP_REQ_TMR_EXPRY:
            {
                //inform the user that device goes to sleep mode after the measuring process
                slp_state=SLP_ENTERED;
                rtc_us_cnfg_slp_state=slp_state;
                nvm_parameter_write(NVM_DATA,USER_CONFIG_SLP_STATE,read_len_from_nvm_idf(USER_CONFIG_SLP_STATE,NVM_DATA),(uint8_t*)&slp_state);
                //nvm_commit(NVM_DATA);
                //SLOW_RAM need to change
                //Once low battery deducted get this from the RTC RAM and commit it in NVM storage
                ESP_LOGW(TAG_SWB,"slp_rq_in__msrng_ste %d",msrng_state_event->event);
            }
            break;
        case CHARGE_STS:
            {
                os_timer_update_config(&charge_tmr_hlr,charge_process_time,0);
            }
            break;
        case LODCL_DATA_ERROR:
            {
                printf("\n\t\t ACT RCVD IN MS ST\t\n");
                //notify the user that data not valid if needed they can do a self recalibration 
                uint32_t msr_error = (msrng_state_event->pld.pld_data);
                nvm_parameter_write(NVM_DATA,SWB_NOTIFY_STS,read_len_from_nvm_idf(SWB_NOTIFY_STS, NVM_DATA),(uint8_t*)&msr_error);
                Con_notify_sts((uint8_t*)&msr_error,CON_NOTIFY_STS,sizeof(msr_error),0,NOTIFY,0);
                if(error_detect_led_not !=0)
                 pattern((error_detect_led_not & 0xFF) ,((error_detect_led_not>>8)&0xFF),((error_detect_led_not>>16)&0xFF),((error_detect_led_not>>32)&0x03),((error_detect_led_not>>40)&0xFF),((error_detect_led_not>>24)&0xFF),0);
                else
                pattern(255,0,0,BREATHE_PATTERN,2,25,0);
                //swb_curr_state=IDLE_STATE;
            }
            break;
        case NO_BOTTLE_MEASURE_CHECK:
            {
                //Its an expected event measure the volume , once measurement complete event received , if it’s a valid volume move back to ilde state , if its  not a valid volume move 
                os_timer_update_config(&read_timer_hndl,READ_DUR,0);
                ldcl_func[ldcl_cur_ste](DATA_READ_REQ);

            }
            break;
        case ACTIVITY_INTRP_DEDUCTN_FAIL:
            {
                //add the error metrics move to invalid state or not TBD 
            }
             break;
         case NORM_TO_HIGH_BTRY_VOLT_DTD:
            {
                uint8_t high_batt_flg = 0;
                if(esp_reset_reason()==ESP_RST_BROWNOUT|| esp_reset_reason() == ESP_RST_POWERON)
                {
                nvm_parameter_read(NVM_DATA,HIGH_BATT_CHG_FLG,read_len_from_nvm_idf(HIGH_BATT_CHG_FLG, NVM_DATA),(uint8_t*)&high_batt_flg);
                }
                else
                {
                  high_batt_flg=rtc_high_chrg;
                }
                if(high_batt_flg == 1 && charger_state != CHARGE_CONNECTED)
                {
                    color_patrn_confg();
                    uint32_t rem_notify = 0;
                    rem_notify = 1 << REM_BAT_BIT;
                    rtc_swb_ntfy=1 << REM_BAT_BIT;
                    nvm_parameter_write(NVM_DATA,SWB_NOTIFY_STS,read_len_from_nvm_idf(SWB_NOTIFY_STS, NVM_DATA),(uint8_t*)&rem_notify);
                   //nvm_commit(NVM_DATA);
                    Con_notify_sts((uint8_t*)&rem_notify,CON_NOTIFY_STS,sizeof(rem_notify),0,NOTIFY,0);;
                    if(pairing_mode_enable == 0)
                    {
                         if (battery_led_not!=0)
                            pattern((battery_led_not & 0xFF) ,((battery_led_not>>8)&0xFF),((battery_led_not>>16)&0xFF),((battery_led_not>>32)&0x03),((battery_led_not>>40)&0xFF),((battery_led_not>>24)&0xFF),0);
                        else   pattern(0,255,0,BREATHE_PATTERN,2,25,0);
                    }
                    high_batt_flg = 0;
                    nvm_parameter_write(NVM_DATA,HIGH_BATT_CHG_FLG,read_len_from_nvm_idf(HIGH_BATT_CHG_FLG, NVM_DATA),(uint8_t*)&high_batt_flg);
                    rtc_high_chrg=high_batt_flg;
                }
            }
            break;
        case NORM_TO_FUNC_LOW_BTRY_DTD:
            {  
            
               esp_rtc_time_sync();
             color_patrn_confg();
                uint32_t rem_notify = 0;
                rem_notify = 1 << REM_LOW_BAT_BIT;
                rtc_swb_ntfy=1 << REM_LOW_BAT_BIT;
                nvm_parameter_write(NVM_DATA,SWB_NOTIFY_STS,read_len_from_nvm_idf(SWB_NOTIFY_STS, NVM_DATA),(uint8_t*)&rem_notify);
                //nvm_commit(NVM_DATA);
                Con_notify_sts((uint8_t*)&rem_notify,CON_NOTIFY_STS,sizeof(rem_notify),0,NOTIFY,0);
                if (battery_low_led_not!=0)
                   pattern((battery_low_led_not & 0xFF) ,((battery_low_led_not>>8)&0xFF),((battery_low_led_not>>16)&0xFF),((battery_low_led_not>>32)&0x03),((battery_low_led_not>>40)&0xFF),((battery_low_led_not>>24)&0xFF),1);
                else pattern(255,0,0,CIRCULAR_PATTERN,6,75,1);
                uint8_t high_batt_flg = 0;
                if(esp_reset_reason()==ESP_RST_BROWNOUT|| esp_reset_reason() == ESP_RST_POWERON)
                {
                nvm_parameter_read(NVM_DATA,HIGH_BATT_CHG_FLG,read_len_from_nvm_idf(HIGH_BATT_CHG_FLG, NVM_DATA),(uint8_t*)&high_batt_flg);
                }
                else
                {
                  high_batt_flg=rtc_high_chrg;
                }
                if(high_batt_flg ==1)
                {
                    high_batt_flg = 0;
                    nvm_parameter_write(NVM_DATA,HIGH_BATT_CHG_FLG,read_len_from_nvm_idf(HIGH_BATT_CHG_FLG, NVM_DATA),(uint8_t*)&high_batt_flg);
                    rtc_high_chrg=high_batt_flg;
                }
            }
            break;
        case  FUNC_TO_NON_FUNC_LOW_BTRY_DTD:
            {   
               
               color_patrn_confg();
                uint32_t rem_notify = 0;
                rem_notify = 1 << REM_LOW_BAT_BIT;
                rtc_swb_ntfy=1 << REM_LOW_BAT_BIT;
                nvm_parameter_write(NVM_DATA,SWB_NOTIFY_STS,read_len_from_nvm_idf(SWB_NOTIFY_STS, NVM_DATA),(uint8_t*)&rem_notify);
                //nvm_commit(NVM_DATA);
                Con_notify_sts((uint8_t*)&rem_notify,CON_NOTIFY_STS,sizeof(rem_notify),0,NOTIFY,0);
                printf("lw btry");
                if (battery_low_led_not!=0)
                   pattern((battery_low_led_not & 0xFF) ,((battery_low_led_not>>8)&0xFF),((battery_low_led_not>>16)&0xFF),((battery_low_led_not>>32)&0x03),((battery_low_led_not>>40)&0xFF),((battery_low_led_not>>24)&0xFF),1);
                else pattern(255,0,0,CIRCULAR_PATTERN,6,75,1);
                os_timer_update_config(&deep_sleep_nf_handle,5000,0);
                uint8_t high_batt_flg = 0;
                if(esp_reset_reason()==ESP_RST_BROWNOUT|| esp_reset_reason() == ESP_RST_POWERON)
                {
                nvm_parameter_read(NVM_DATA,HIGH_BATT_CHG_FLG,read_len_from_nvm_idf(HIGH_BATT_CHG_FLG, NVM_DATA),(uint8_t*)&high_batt_flg);
                }
                else
                {
                  high_batt_flg=rtc_high_chrg;
                }
                if(high_batt_flg ==1)
                {
                    high_batt_flg = 0;
                    nvm_parameter_write(NVM_DATA,HIGH_BATT_CHG_FLG,read_len_from_nvm_idf(HIGH_BATT_CHG_FLG, NVM_DATA),(uint8_t*)&high_batt_flg);
                    rtc_high_chrg=high_batt_flg;
                }
                nvm_commit(NVM_DATA);
            }
            break;
        case SLP_WKE_UP_TMR_EXPRY:
            if(slp_state==SLP_ENTERED)
            {
                //slp_state=NO_SLP_PROCESS;
                slp_state=SLP_RCVD;
                rtc_us_cnfg_slp_state=slp_state;
                nvm_parameter_write(NVM_DATA,USER_CONFIG_SLP_STATE,read_len_from_nvm_idf(USER_CONFIG_SLP_STATE,NVM_DATA),(uint8_t*)&slp_state);
                //nvm_commit(NVM_DATA);
                //SLOW_RAM need to change
                //Once low battery deducted get this from the RTC RAM and commit it in NVM storage
                convert_hour_min_to_epoch(usr_prms_rec.inactive_time,usr_prms_rec.inactive_dur,1);
                //here we need to start the next schedule process
            }
            check_pending_remdrs_process();
            break;
        case PRDIC_TMR_EXP:
            send_periodic_data_swb();
            break;
        case SELF_RECAL_REQ:
            {
                uint32_t msr_error = (msrng_state_event->pld.pld_data);
                Con_notify_sts((uint8_t*)&msr_error,CON_NOTIFY_STS,sizeof(msr_error),0,NOTIFY,0);
                s_con_recal_resp con_recal_resp_5={0};
                con_recal_resp_5.cal_ste=RECAL_NOT_COMPLED;
                con_recal_resp_5.last_cal_cmd=0;
                con_recal_resp_5.last_cal_cmd_sts=4;
                memcpy(&recal_query,&con_recal_resp_5,sizeof(s_con_recal_resp));
                recal_upd_val(&con_recal_resp_5);
                Con_recal_req(0,CON_RECAL_REQ,sizeof(s_recal_query),0,NOTIFY,0);
                recal_sts_flag=0;
                nvm_parameter_write(NVM_DATA,NVM_RECAL_SCS_FLG,read_len_from_nvm_idf(NVM_RECAL_SCS_FLG,NVM_DATA),(uint8_t*)&recal_sts_flag);
                swb_curr_state=CAL_STATE;
            }
            break; 
       
        case TIME_RESYNCED:
        case TIME_SYNC_RES:
        case TIME_OUT_OF_SYNC:
        case CONNECTIVITY_YES:
        case CONNECTIVITY_NO:
        case NVM_COMMIT_EVENT:
            common_event_hdlr(msrng_state_event);
            break;
        case CHARGER_ERROR:
        {
                uint32_t chrg_error = (msrng_state_event->pld.pld_data);
                nvm_parameter_write(NVM_DATA,SWB_NOTIFY_STS,read_len_from_nvm_idf(SWB_NOTIFY_STS, NVM_DATA),(uint8_t*)& chrg_error);
                Con_notify_sts((uint8_t*)&chrg_error,CON_NOTIFY_STS,sizeof(chrg_error),0,NOTIFY,0);
                if(error_detect_led_not !=0)
                 pattern((error_detect_led_not & 0xFF) ,((error_detect_led_not>>8)&0xFF),((error_detect_led_not>>16)&0xFF),((error_detect_led_not>>32)&0x03),((error_detect_led_not>>40)&0xFF),((error_detect_led_not>>24)&0xFF),0);
                else
                pattern(255,0,0,BREATHE_PATTERN,2,25,0);
                
        }
        break;
        case MAX_CONSP_TMR_EXPRY:
        case DEV_PWR_ON:
        case EMT_RECAL_SCS:
        case EMT_RECAL_FAIL:
        case FUL_RECAL_SCS:
        case FUL_RECAL_FAIL:
        case PEND_SLEP_REQ:
        case LDCL_OR_ADXL_RECOVERY:
        case INACTIVITY_INTRP_DEDUCTN_FAIL:
        case RMNDR_TMR_EXPRY:
        case FRESH_NES_TMR_EXPRY:
        case SNZ_TMR_EXPRY:
        default:
            ESP_LOGW(TAG_SWB,"MSR rcvd event=%d",msrng_state_event->event);
            break;
    }
}

void no_bottle_state_hdlr(controller_event_info* no_bottle_state_event)
{
    ESP_LOGW(TAG_SWB,"no_btl_st_evnt rcvd evnt=%d",no_bottle_state_event->event);
    switch (no_bottle_state_event->event)
    {
        case ACT_INTR:
            {
                uint8_t reg_data=i2c_read_reg(ADXL345_SENSOR_ADDR,ADXL345_REG_INT_SOURCE);
                ldcl_func[ldcl_cur_ste](ACT);
                ESP_LOGW(TAG_SWB,"act_intr_no_btl %x\n",reg_data);
                break;
            }
        case INACT_INTR:
            {
                uint8_t reg_data=i2c_read_reg(ADXL345_SENSOR_ADDR,ADXL345_REG_INT_SOURCE);
                ESP_LOGW(TAG_SWB,"inact_intr_no_btl %x\n",reg_data);
                // uint32_t water_consum_pr_sn = load_cell_get_value(VALUE);
                // water_consum_pr_sn = (water_consum_pr_sn * CF_FACTOR);
                // pre_volume = water_consum_pr_sn;
                uint8_t recal_sts=0;
                nvm_parameter_read(NVM_DATA,NVM_RECAL_SCS_FLG,read_len_from_nvm_idf(NVM_RECAL_SCS_FLG,NVM_DATA),(uint8_t*)&recal_sts);

                if(recal_sts)
                {
                    ldcl_func[ldcl_cur_ste](DATA_READ_REQ);
                    nvm_parameter_write(NVM_DATA,NVM_SWB_PRE_VOLUME,read_len_from_nvm_idf(NVM_SWB_PRE_VOLUME,NVM_DATA),(uint8_t*)&pre_volume);               swb_curr_state=IDLE_STATE;
                }
                else
                {
                     swb_curr_state=CAL_STATE;
                }

                /*swb_curr_state=MSRNG_STATE;
                  queue_event_send(CTRLR_THREAD,NO_BOTTLE_MEASURE_CHECK,NULL,0,IPC_THREAD_CONTEXT,PLD_NOT_PRESENT,IPC_PLD_FREE_NOT_REQ,controller_queue);*/
            }
            break;
        case SHUT_DWN_EVNT:
            {

                uint32_t rem_notify = 0;
                rem_notify = 1 << REM_SHT_DWN;
                rtc_swb_ntfy = 1<< REM_SHT_DWN;
                nvm_parameter_write(NVM_DATA,SWB_NOTIFY_STS,read_len_from_nvm_idf(SWB_NOTIFY_STS, NVM_DATA),(uint8_t*)&rem_notify);
                //nvm_commit(NVM_DATA);
                Con_notify_sts((uint8_t*)&rem_notify,CON_NOTIFY_STS,sizeof(rem_notify),0,NOTIFY,0);
                ESP_LOGW(TAG_SWB,"sht_dwn_strt");
                deep_slp_entered=1;
                rtc_dp_slp = deep_slp_entered;
                nvm_parameter_write(NVM_DATA,NVM_DEEP_SLEEP_ENTERED,read_len_from_nvm_idf(NVM_DEEP_SLEEP_ENTERED,NVM_DATA),(uint8_t*)&deep_slp_entered);
                //nvm_commit(NVM_DATA);
                swb_curr_state=CONTAINER_PWR_OFF_STATE;
                dimmer_RGB_off();
                //portDISABLE_INTERRUPTS();
                //esp_sleep_enable_ext0_wakeup(CHARGER_PIN,0);
                esp_sleep_enable_ext1_wakeup(1ULL<<AND_PIN,0);
                 hibernate();
                 gpio_set_level(PSHOLD_PIN, 0);
                get_wakeup_source(NO_SLEEP);
            }
            break;
        case RECAL_REQ:
            {
                //indicate the user that device is in no bottle state , place the bottle then initiate the recalibration process
                ESP_LOGW(TAG_SWB,"rcl rq no btl");
                ESP_LOGW(TAG_SWB,"rcl rq no btl");
                //os_timer_update_config(&read_timer_hndl,READ_DUR,0);
                recal_req_msg(no_bottle_state_event);
                tran.trans_id=  (*(uint8_t *)no_bottle_state_event->pld.pld_ptr);
                tran.intf =*(uint8_t *)(no_bottle_state_event->pld.pld_ptr+1);

            }
            break;
        case SLP_REQ_TMR_EXPRY:
            {
                sleep_mode_actions();
            }
            break;
        case CHARGE_STS:
            { 
                //this event not triggered need to fix this in next release
                swb_curr_state=MSRNG_STATE;//****NEED TO CHECK****
                queue_event_send(CTRLR_THREAD,NO_BOTTLE_MEASURE_CHECK,NULL,0,IPC_THREAD_CONTEXT,PLD_NOT_PRESENT,IPC_PLD_FREE_NOT_REQ,controller_queue);

                os_timer_update_config(&charge_tmr_hlr,charge_process_time,0);
            }
            break;
        case INACTIVITY_INTRP_DEDUCTN_FAIL:
            {
                //add the error metrics 
                //move to invalid or not TBD
            }
            break;
        case ACTIVITY_INTRP_DEDUCTN_FAIL:
            {
                //add the error metrics
                //move to invalid or not TBD
            }
            break;
        
         case NORM_TO_HIGH_BTRY_VOLT_DTD:
            {
                uint8_t high_batt_flg = 0;
                if(esp_reset_reason()==ESP_RST_BROWNOUT|| esp_reset_reason() == ESP_RST_POWERON)
                {
                nvm_parameter_read(NVM_DATA,HIGH_BATT_CHG_FLG,read_len_from_nvm_idf(HIGH_BATT_CHG_FLG, NVM_DATA),(uint8_t*)&high_batt_flg);
                }
                else
                {
                  high_batt_flg=rtc_high_chrg;
                }
                if(high_batt_flg == 1 && charger_state != CHARGE_CONNECTED)
                {
                    color_patrn_confg();
                    uint32_t rem_notify = 0;
                    rem_notify = 1 << REM_BAT_BIT;
                    rtc_swb_ntfy=1 << REM_BAT_BIT;
                    nvm_parameter_write(NVM_DATA,SWB_NOTIFY_STS,read_len_from_nvm_idf(SWB_NOTIFY_STS, NVM_DATA),(uint8_t*)&rem_notify);
                   //nvm_commit(NVM_DATA);
                    Con_notify_sts((uint8_t*)&rem_notify,CON_NOTIFY_STS,sizeof(rem_notify),0,NOTIFY,0);;
                    if(pairing_mode_enable == 0)
                    {
                         if (battery_led_not!=0)
                            pattern((battery_led_not & 0xFF) ,((battery_led_not>>8)&0xFF),((battery_led_not>>16)&0xFF),((battery_led_not>>32)&0x03),((battery_led_not>>40)&0xFF),((battery_led_not>>24)&0xFF),0);
                        else   pattern(0,255,0,BREATHE_PATTERN,2,25,0);
                    }
                    high_batt_flg = 0;
                    nvm_parameter_write(NVM_DATA,HIGH_BATT_CHG_FLG,read_len_from_nvm_idf(HIGH_BATT_CHG_FLG, NVM_DATA),(uint8_t*)&high_batt_flg);
                    rtc_high_chrg=high_batt_flg;
                }
            }
            break;
        case NORM_TO_FUNC_LOW_BTRY_DTD:
            {  
            
               esp_rtc_time_sync();
             color_patrn_confg();
                uint32_t rem_notify = 0;
                rem_notify = 1 << REM_LOW_BAT_BIT;
                rtc_swb_ntfy=1 << REM_LOW_BAT_BIT;
                nvm_parameter_write(NVM_DATA,SWB_NOTIFY_STS,read_len_from_nvm_idf(SWB_NOTIFY_STS, NVM_DATA),(uint8_t*)&rem_notify);
                //nvm_commit(NVM_DATA);
                Con_notify_sts((uint8_t*)&rem_notify,CON_NOTIFY_STS,sizeof(rem_notify),0,NOTIFY,0);
                if (battery_low_led_not!=0)
                   pattern((battery_low_led_not & 0xFF) ,((battery_low_led_not>>8)&0xFF),((battery_low_led_not>>16)&0xFF),((battery_low_led_not>>32)&0x03),((battery_low_led_not>>40)&0xFF),((battery_low_led_not>>24)&0xFF),1);
                else pattern(255,0,0,CIRCULAR_PATTERN,6,75,1);
                uint8_t high_batt_flg = 0;
                if(esp_reset_reason()==ESP_RST_BROWNOUT|| esp_reset_reason() == ESP_RST_POWERON)
                {
                nvm_parameter_read(NVM_DATA,HIGH_BATT_CHG_FLG,read_len_from_nvm_idf(HIGH_BATT_CHG_FLG, NVM_DATA),(uint8_t*)&high_batt_flg);
                }
                else
                {
                  high_batt_flg=rtc_high_chrg;
                }
                if(high_batt_flg ==1)
                {
                    high_batt_flg = 0;
                    nvm_parameter_write(NVM_DATA,HIGH_BATT_CHG_FLG,read_len_from_nvm_idf(HIGH_BATT_CHG_FLG, NVM_DATA),(uint8_t*)&high_batt_flg);
                    rtc_high_chrg=high_batt_flg;
                }
            }
            break;
        case  FUNC_TO_NON_FUNC_LOW_BTRY_DTD:
            {   
               
               color_patrn_confg();
                uint32_t rem_notify = 0;
                rem_notify = 1 << REM_LOW_BAT_BIT;
                rtc_swb_ntfy=1 << REM_LOW_BAT_BIT;
                nvm_parameter_write(NVM_DATA,SWB_NOTIFY_STS,read_len_from_nvm_idf(SWB_NOTIFY_STS, NVM_DATA),(uint8_t*)&rem_notify);
                //nvm_commit(NVM_DATA);
                Con_notify_sts((uint8_t*)&rem_notify,CON_NOTIFY_STS,sizeof(rem_notify),0,NOTIFY,0);
                printf("lw btry");
                if (battery_low_led_not!=0)
                   pattern((battery_low_led_not & 0xFF) ,((battery_low_led_not>>8)&0xFF),((battery_low_led_not>>16)&0xFF),((battery_low_led_not>>32)&0x03),((battery_low_led_not>>40)&0xFF),((battery_low_led_not>>24)&0xFF),1);
                else pattern(255,0,0,CIRCULAR_PATTERN,6,75,1);
                os_timer_update_config(&deep_sleep_nf_handle,5000,0);
                uint8_t high_batt_flg = 0;
                if(esp_reset_reason()==ESP_RST_BROWNOUT|| esp_reset_reason() == ESP_RST_POWERON)
                {
                nvm_parameter_read(NVM_DATA,HIGH_BATT_CHG_FLG,read_len_from_nvm_idf(HIGH_BATT_CHG_FLG, NVM_DATA),(uint8_t*)&high_batt_flg);
                }
                else
                {
                  high_batt_flg=rtc_high_chrg;
                }
                if(high_batt_flg ==1)
                {
                    high_batt_flg = 0;
                    nvm_parameter_write(NVM_DATA,HIGH_BATT_CHG_FLG,read_len_from_nvm_idf(HIGH_BATT_CHG_FLG, NVM_DATA),(uint8_t*)&high_batt_flg);
                    rtc_high_chrg=high_batt_flg;
                }
                nvm_commit(NVM_DATA);
            }
            break;
        case PRDIC_TMR_EXP:
            send_periodic_data_swb();
            break;
        case TIME_RESYNCED:
        case TIME_SYNC_RES:
        case TIME_OUT_OF_SYNC:
        case CONNECTIVITY_YES:
        case CONNECTIVITY_NO:
        case NVM_COMMIT_EVENT:
            common_event_hdlr(no_bottle_state_event);
            break;
        case CHARGER_ERROR:
        {
                uint32_t chrg_error = (no_bottle_state_event->pld.pld_data);
                nvm_parameter_write(NVM_DATA,SWB_NOTIFY_STS,read_len_from_nvm_idf(SWB_NOTIFY_STS, NVM_DATA),(uint8_t*)& chrg_error);
                Con_notify_sts((uint8_t*)&chrg_error,CON_NOTIFY_STS,sizeof(chrg_error),0,NOTIFY,0);
                if(error_detect_led_not !=0)
                 pattern((error_detect_led_not & 0xFF) ,((error_detect_led_not>>8)&0xFF),((error_detect_led_not>>16)&0xFF),((error_detect_led_not>>32)&0x03),((error_detect_led_not>>40)&0xFF),((error_detect_led_not>>24)&0xFF),0);
                else
                pattern(255,0,0,BREATHE_PATTERN,2,25,0);
                
        }
        break;
        case SLP_WKE_UP_TMR_EXPRY:
            {
                //inform the user that device woken up and its in no bottle state
                if(slp_state==SLP_ENTERED)
                {
                    //slp_state=NO_SLP_PROCESS;
                    slp_state=SLP_RCVD;
                    rtc_us_cnfg_slp_state=slp_state;
                    nvm_parameter_write(NVM_DATA,USER_CONFIG_SLP_STATE,read_len_from_nvm_idf(USER_CONFIG_SLP_STATE,NVM_DATA),(uint8_t*)&slp_state);
                    //nvm_commit(NVM_DATA);
                    //SLOW_RAM need to change
                    //Once low battery deducted get this from the RTC RAM and commit it in NVM storage
                    convert_hour_min_to_epoch(usr_prms_rec.inactive_time,usr_prms_rec.inactive_dur,1);
                    //here we need to start the next schedule process
                }
            }
            break;
        case MEAS_CMPLTD:
            {
                curr_volume = (no_bottle_state_event->pld.pld_data);
                pre_volume = curr_volume;
                ESP_LOGW(TAG_SWB,"no_btl pr vl updtd %u ",pre_volume);
                uint8_t no_bt=1;
                rtc_no_bt =no_bt;
                nvm_parameter_write(NVM_DATA,NVM_NO_BTL_DET,read_len_from_nvm_idf(NVM_NO_BTL_DET,NVM_DATA),(uint8_t*)&no_bt);
                break;
            }
        case DEV_PWR_ON:
        {
                printf("in dev pwr on\n");
                //gpio_set_level(PSHOLD_PIN, 1);
         if(Provisioning_status_read_from_flash() == 1)
                {
                    queue_event_send(CTRLR_THREAD,CONNECIVITY_MODE,NULL,0,IPC_THREAD_CONTEXT,PLD_NOT_PRESENT,IPC_PLD_FREE_NOT_REQ,controller_queue);
                }
                else
                {
                    queue_event_send(CTRLR_THREAD,PAIRING_MODE,NULL,0,IPC_THREAD_CONTEXT,PLD_NOT_PRESENT,IPC_PLD_FREE_NOT_REQ,controller_queue);
                }
                if (((usr_prms_rec.en_dis_alert_nofi & (1<<CNST_GLW_ENDIS_BIT))>>CNST_GLW_ENDIS_BIT)==1)
                {
                if (bottle_led_not != 0)
                    const_glow_on(bottle_led_not & 0xFF,(bottle_led_not >> 8)& 0xFF, (bottle_led_not >> 16)& 0xFF);
                else
                    const_glow_on(255,255, 0);
                }
               else
                {
                 const_glow_off();
                }
                nvm_parameter_read(NVM_DATA,NVM_RECAL_SCS_FLG,read_len_from_nvm_idf(NVM_RECAL_SCS_FLG, NVM_DATA),(uint8_t*)&recal_sts_flag);
                btry_adc_periodic_start();
                uint32_t adxl_err_flg = 0;
                //nvm_parameter_read(NVM_DATA,NVM_SENS_ERR,read_len_from_nvm_idf(NVM_SENS_ERR, NVM_DATA),(uint8_t*)&adxl_err_flg);
                nvm_parameter_read(NVM_DATA,ADXL_ERR_FLG,read_len_from_nvm_idf(ADXL_ERR_FLG,NVM_DATA),(uint8_t*)&adxl_err_flg);
                ESP_LOGW(TAG_SWB,"ADXL_ERR_FLG %d",adxl_err_flg);
                if((adxl_err_flg & 0x01 ) ==0)
                {
                    accel_start();
                    accl_interrupt_config(drv_pin.intr_2,drv_pin.intr_1);
                    nvm_parameter_read(NVM_DATA,ADXL_ERR_CNT,read_len_from_nvm_idf(ADXL_ERR_CNT,NVM_DATA),(uint8_t*)&inactivity_error_metric_cnt);

                }
                else
                {
                   uint32_t  rem_notify =0; 
                    rem_notify = 1 << REM_ADXL_ERR;
                    rtc_swb_ntfy =1<< REM_ADXL_ERR;
                    nvm_parameter_write(NVM_DATA,SWB_NOTIFY_STS,read_len_from_nvm_idf(SWB_NOTIFY_STS, NVM_DATA),(uint8_t*)&rem_notify);
                    //nvm_commit(NVM_DATA);
                    Con_notify_sts((uint8_t*)&rem_notify,CON_NOTIFY_STS,sizeof(rem_notify),0,NOTIFY,0);

                }
                }
                break;
        case EMT_RECAL_SCS:
        case EMT_RECAL_FAIL:
        case FUL_RECAL_SCS:
        case FUL_RECAL_FAIL:
        case FIRST_TIME_MEASURE:
        case MEAS_TIMER_EXPIRY:
        case PEND_SLEP_REQ:
        case LODCL_DATA_ERROR:
        case NO_BOTTLE_MEASURE_CHECK:
        case LDCL_OR_ADXL_RECOVERY:
        case RMNDR_TMR_EXPRY:
        case FRESH_NES_TMR_EXPRY:
        case SNZ_TMR_EXPRY:
        case SELF_RECAL_REQ:
        default:
            ESP_LOGW(TAG_SWB,"no_btl_evnt=%d",no_bottle_state_event->event);
            break;
    }
}
void invalid_state_hdlr(controller_event_info* invalid_state_event)
{
    ESP_LOGW(TAG_SWB,"invld_ste_evnt rcvd evnt=%d",invalid_state_event->event);
    switch (invalid_state_event->event)
    {

        case ACT_INTR:
            {
                uint8_t reg_data=i2c_read_reg(ADXL345_SENSOR_ADDR,ADXL345_REG_INT_SOURCE);
                ESP_LOGW(TAG_SWB,"act_intr_invld_st %x\n",reg_data);
                break;
            }
        case INACT_INTR:
            {
                uint8_t reg_data=i2c_read_reg(ADXL345_SENSOR_ADDR,ADXL345_REG_INT_SOURCE);
                ESP_LOGW(TAG_SWB,"inact_intr_invld_st %x\n",reg_data);
            }
            break;
        case SHUT_DWN_EVNT:
            {

                uint32_t rem_notify = 0;
                rem_notify = 1 << REM_SHT_DWN;
                rtc_swb_ntfy= 1<<REM_SHT_DWN;
                nvm_parameter_write(NVM_DATA,SWB_NOTIFY_STS,read_len_from_nvm_idf(SWB_NOTIFY_STS, NVM_DATA),(uint8_t*)&rem_notify);
                //nvm_commit(NVM_DATA);
                Con_notify_sts((uint8_t*)&rem_notify,CON_NOTIFY_STS,sizeof(rem_notify),0,NOTIFY,0);
                ESP_LOGW(TAG_SWB,"sht_dwn_strt");
                deep_slp_entered=1;
                rtc_dp_slp= deep_slp_entered;
                nvm_parameter_write(NVM_DATA,NVM_DEEP_SLEEP_ENTERED,read_len_from_nvm_idf(NVM_DEEP_SLEEP_ENTERED,NVM_DATA),(uint8_t*)&deep_slp_entered);
                //nvm_commit(NVM_DATA);
                swb_curr_state=CONTAINER_PWR_OFF_STATE;
                dimmer_RGB_off();
                //portDISABLE_INTERRUPTS();
                //esp_sleep_enable_ext0_wakeup(CHARGER_PIN,0);
                esp_sleep_enable_ext1_wakeup(1ULL<<AND_PIN,0);
                 hibernate();
                 gpio_set_level(PSHOLD_PIN, 0);
                get_wakeup_source(NO_SLEEP);
            }
            break;
        case RECAL_REQ:
            {
                //process the request and send the request to LDCL FSM
                //send the recalibration start indication to app
                ESP_LOGW(TAG_SWB,"rcl rq no btl");
                os_timer_update_config(&read_timer_hndl,READ_DUR,0);
                recal_req_msg(invalid_state_event);
                tran.trans_id=  (*(uint8_t *)invalid_state_event->pld.pld_ptr);
                tran.intf =*(uint8_t *)(invalid_state_event->pld.pld_ptr+1);
#if 0
                s_con_recal_resp con_recal_resp_4={0};
                con_recal_resp_4.cal_ste=RECAL_NOT_COMPLED;
                con_recal_resp_4.last_cal_cmd=0;
                con_recal_resp_4.last_cal_cmd_sts=4;
                recal_upd_val(&con_recal_resp_4);
#endif 
                
            }
            break;
        case SELF_RECAL_REQ:
            {
                //process the request and send the request to LDCL FSM
                //send the recalibration start indication to app
                s_con_recal_resp con_recal_resp_5={0};
                con_recal_resp_5.cal_ste=RECAL_NOT_COMPLED;
                con_recal_resp_5.last_cal_cmd=0;
                con_recal_resp_5.last_cal_cmd_sts=4;
                memcpy(&recal_query,&con_recal_resp_5,sizeof(s_con_recal_resp));
                recal_upd_val(&con_recal_resp_5);
                Con_recal_req(0,CON_RECAL_REQ,sizeof(s_recal_query),0,NOTIFY,0);
                swb_curr_state=CAL_STATE;
            }
            break;

        case SLP_REQ_TMR_EXPRY:
            {
                sleep_mode_actions();
            }
            break;
        case SLP_WKE_UP_TMR_EXPRY:
            {
                //inform the user that device is in invalid state and don't process the pending remainders
                if(slp_state==SLP_ENTERED)
                {
                    //slp_state=NO_SLP_PROCESS;
                    slp_state=SLP_RCVD;
                    rtc_us_cnfg_slp_state=slp_state;
                    nvm_parameter_write(NVM_DATA,USER_CONFIG_SLP_STATE,read_len_from_nvm_idf(USER_CONFIG_SLP_STATE,NVM_DATA),(uint8_t*)&slp_state);
                    //nvm_commit(NVM_DATA);
                    //SLOW_RAM need to change
                    //Once low battery deducted get this from the RTC RAM and commit it in NVM storage
                    convert_hour_min_to_epoch(usr_prms_rec.inactive_time,usr_prms_rec.inactive_dur,1);
                    //here we need to start the next schedule process
                }
            }
            break;
        case CHARGE_STS:
            {
                //put one variable and store invalid state , once charge disconnected remains the invalid state 
                os_timer_update_config(&charge_tmr_hlr,charge_process_time,0);

            }
            break;
        case LODCL_DATA_ERROR:
            {
                //notify the user that data not valid if needed they can do a self recalibration 

            }
            break;
        case ACTIVITY_INTRP_DEDUCTN_FAIL:
            {
                // add the error metrics 
            }
            break;
        case INACTIVITY_INTRP_DEDUCTN_FAIL:
            {
                // add the error metrics 
            }
            break;
        case LDCL_OR_ADXL_RECOVERY:
            {
                //recover the device and indicate the user that device have recovered
                swb_curr_state=IDLE_STATE;
            }
            break;
         case NORM_TO_HIGH_BTRY_VOLT_DTD:
            {
                uint8_t high_batt_flg = 0;
                if(esp_reset_reason()==ESP_RST_BROWNOUT|| esp_reset_reason() == ESP_RST_POWERON)
                {
                nvm_parameter_read(NVM_DATA,HIGH_BATT_CHG_FLG,read_len_from_nvm_idf(HIGH_BATT_CHG_FLG, NVM_DATA),(uint8_t*)&high_batt_flg);
                }
                else
                {
                  high_batt_flg=rtc_high_chrg;
                }
                if(high_batt_flg == 1 && charger_state != CHARGE_CONNECTED)
                {
                    color_patrn_confg();
                    uint32_t rem_notify = 0;
                    rem_notify = 1 << REM_BAT_BIT;
                    rtc_swb_ntfy=1 << REM_BAT_BIT;
                    nvm_parameter_write(NVM_DATA,SWB_NOTIFY_STS,read_len_from_nvm_idf(SWB_NOTIFY_STS, NVM_DATA),(uint8_t*)&rem_notify);
                   //nvm_commit(NVM_DATA);
                    Con_notify_sts((uint8_t*)&rem_notify,CON_NOTIFY_STS,sizeof(rem_notify),0,NOTIFY,0);;
                    if(pairing_mode_enable == 0)
                    {
                         if (battery_led_not!=0)
                            pattern((battery_led_not & 0xFF) ,((battery_led_not>>8)&0xFF),((battery_led_not>>16)&0xFF),((battery_led_not>>32)&0x03),((battery_led_not>>40)&0xFF),((battery_led_not>>24)&0xFF),0);
                        else   pattern(0,255,0,BREATHE_PATTERN,2,25,0);
                    }
                    high_batt_flg = 0;
                    nvm_parameter_write(NVM_DATA,HIGH_BATT_CHG_FLG,read_len_from_nvm_idf(HIGH_BATT_CHG_FLG, NVM_DATA),(uint8_t*)&high_batt_flg);
                    rtc_high_chrg=high_batt_flg;
                }
            }
            break;
        case NORM_TO_FUNC_LOW_BTRY_DTD:
            {  
            
               esp_rtc_time_sync();
             color_patrn_confg();
                uint32_t rem_notify = 0;
                rem_notify = 1 << REM_LOW_BAT_BIT;
                rtc_swb_ntfy=1 << REM_LOW_BAT_BIT;
                nvm_parameter_write(NVM_DATA,SWB_NOTIFY_STS,read_len_from_nvm_idf(SWB_NOTIFY_STS, NVM_DATA),(uint8_t*)&rem_notify);
                //nvm_commit(NVM_DATA);
                Con_notify_sts((uint8_t*)&rem_notify,CON_NOTIFY_STS,sizeof(rem_notify),0,NOTIFY,0);
                if (battery_low_led_not!=0)
                   pattern((battery_low_led_not & 0xFF) ,((battery_low_led_not>>8)&0xFF),((battery_low_led_not>>16)&0xFF),((battery_low_led_not>>32)&0x03),((battery_low_led_not>>40)&0xFF),((battery_low_led_not>>24)&0xFF),1);
                else pattern(255,0,0,CIRCULAR_PATTERN,6,75,1);
                uint8_t high_batt_flg = 0;
                if(esp_reset_reason()==ESP_RST_BROWNOUT|| esp_reset_reason() == ESP_RST_POWERON)
                {
                nvm_parameter_read(NVM_DATA,HIGH_BATT_CHG_FLG,read_len_from_nvm_idf(HIGH_BATT_CHG_FLG, NVM_DATA),(uint8_t*)&high_batt_flg);
                }
                else
                {
                  high_batt_flg=rtc_high_chrg;
                }
                if(high_batt_flg ==1)
                {
                    high_batt_flg = 0;
                    nvm_parameter_write(NVM_DATA,HIGH_BATT_CHG_FLG,read_len_from_nvm_idf(HIGH_BATT_CHG_FLG, NVM_DATA),(uint8_t*)&high_batt_flg);
                    rtc_high_chrg=high_batt_flg;
                }
            }
            break;
        case  FUNC_TO_NON_FUNC_LOW_BTRY_DTD:
            {   
               
               color_patrn_confg();
                uint32_t rem_notify = 0;
                rem_notify = 1 << REM_LOW_BAT_BIT;
                rtc_swb_ntfy=1 << REM_LOW_BAT_BIT;
                nvm_parameter_write(NVM_DATA,SWB_NOTIFY_STS,read_len_from_nvm_idf(SWB_NOTIFY_STS, NVM_DATA),(uint8_t*)&rem_notify);
                //nvm_commit(NVM_DATA);
                Con_notify_sts((uint8_t*)&rem_notify,CON_NOTIFY_STS,sizeof(rem_notify),0,NOTIFY,0);
                printf("lw btry");
                if (battery_low_led_not!=0)
                   pattern((battery_low_led_not & 0xFF) ,((battery_low_led_not>>8)&0xFF),((battery_low_led_not>>16)&0xFF),((battery_low_led_not>>32)&0x03),((battery_low_led_not>>40)&0xFF),((battery_low_led_not>>24)&0xFF),1);
                else pattern(255,0,0,CIRCULAR_PATTERN,6,75,1);
                os_timer_update_config(&deep_sleep_nf_handle,5000,0);
                uint8_t high_batt_flg = 0;
                if(esp_reset_reason()==ESP_RST_BROWNOUT|| esp_reset_reason() == ESP_RST_POWERON)
                {
                nvm_parameter_read(NVM_DATA,HIGH_BATT_CHG_FLG,read_len_from_nvm_idf(HIGH_BATT_CHG_FLG, NVM_DATA),(uint8_t*)&high_batt_flg);
                }
                else
                {
                  high_batt_flg=rtc_high_chrg;
                }
                if(high_batt_flg ==1)
                {
                    high_batt_flg = 0;
                    nvm_parameter_write(NVM_DATA,HIGH_BATT_CHG_FLG,read_len_from_nvm_idf(HIGH_BATT_CHG_FLG, NVM_DATA),(uint8_t*)&high_batt_flg);
                    rtc_high_chrg=high_batt_flg;
                }
                nvm_commit(NVM_DATA);
            }
            break;
        case PRDIC_TMR_EXP:
            send_periodic_data_swb();
            break;
        case TIME_RESYNCED:
        case TIME_SYNC_RES:
        case TIME_OUT_OF_SYNC:
        case CONNECTIVITY_YES:
        case CONNECTIVITY_NO:
        case NVM_COMMIT_EVENT:
            common_event_hdlr(invalid_state_event);
            break;
        case CHARGER_ERROR:
        {
                uint32_t chrg_error = (invalid_state_event->pld.pld_data);
                nvm_parameter_write(NVM_DATA,SWB_NOTIFY_STS,read_len_from_nvm_idf(SWB_NOTIFY_STS, NVM_DATA),(uint8_t*)& chrg_error);
                Con_notify_sts((uint8_t*)&chrg_error,CON_NOTIFY_STS,sizeof(chrg_error),0,NOTIFY,0);
                if(error_detect_led_not !=0)
                 pattern((error_detect_led_not & 0xFF) ,((error_detect_led_not>>8)&0xFF),((error_detect_led_not>>16)&0xFF),((error_detect_led_not>>32)&0x03),((error_detect_led_not>>40)&0xFF),((error_detect_led_not>>24)&0xFF),0);
                else
                pattern(255,0,0,BREATHE_PATTERN,2,25,0);
                
        }
        break;
        case EMT_RECAL_SCS:
        case EMT_RECAL_FAIL:
        case FUL_RECAL_SCS:
        case FUL_RECAL_FAIL:
        case MEAS_CMPLTD:
        case DEV_PWR_ON:
        case FIRST_TIME_MEASURE:
        case MEAS_TIMER_EXPIRY:
        case PEND_SLEP_REQ:
        case NO_BOTTLE_MEASURE_CHECK:
        case RMNDR_TMR_EXPRY:
        case FRESH_NES_TMR_EXPRY:
        case SNZ_TMR_EXPRY:
        default:
            ESP_LOGW(TAG_SWB,"invld evnt=%d",invalid_state_event->event);
            break;
    }
}

void frshns_timer_actions(void)
{
    time_t frshnes_strt_time=0;
    time_t frshnes_end_time=0;
    time_t usg_rem_end_time=0;
    time_t usg_rem_start_time=0;
    uint8_t freshness_expired=0;
    if(esp_reset_reason()==ESP_RST_BROWNOUT|| esp_reset_reason() == ESP_RST_POWERON)
    {
       nvm_parameter_read(NVM_DATA,NVM_FRSHNS_REM_END_TIME,read_len_from_nvm_idf(NVM_FRSHNS_REM_END_TIME, NVM_DATA),\
            (uint8_t*)&frshnes_end_time); 
    }
    else
    {
    
            frshnes_end_time = rtc_frsh_end_time;
    }
    if(read_time_sync_status())
    { 
        time_t cur_time = get_time();

        if(cur_time > frshnes_end_time)//to ensure that usage and snooze reminders start only after the fresh expiry 
        {
            if(((usr_prms_rec.en_dis_alert_nofi & (1<<USG_ENDIS_BIT))>>USG_ENDIS_BIT) && (slp_state!= SLP_ENTERED))
            {
                usg_rem_start_time=get_time();
                usg_rem_end_time = usg_rem_start_time+ (usr_prms_rec.usage_remainder*MIN_TO_SEC);
                //usg_rem_end_time = usg_rem_start_time+ (usr_prms_rec.usage_remainder);
                nvm_parameter_write(NVM_DATA,NVM_USG_REM_STRT_TIME,read_len_from_nvm_idf(NVM_USG_REM_STRT_TIME,NVM_DATA),(uint8_t*)&usg_rem_start_time);
                nvm_parameter_write(NVM_DATA,NVM_USG_REM_END_TIME,read_len_from_nvm_idf(NVM_USG_REM_END_TIME,NVM_DATA),(uint8_t*)&usg_rem_end_time);
                rtc_usg_remdr_strt_time=usg_rem_start_time;
                rtc_usg_remdr_end_time=usg_rem_end_time;
                os_timer_update_config(&rmndr_tmr_hndl,usr_prms_rec.usage_remainder*MIN_TO_MILISEC,0); // update with user variable 
            }
        }

        if((usr_prms_rec.freshness_tmr_rem!=0) && ((usr_prms_rec.en_dis_alert_nofi & (1<<FRESHNESS_ENDIS_BIT))>>FRESHNESS_ENDIS_BIT))
        {
            frshnes_strt_time=get_time();
            frshnes_end_time=frshnes_strt_time + (usr_prms_rec.freshness_tmr_rem*60*MIN_TO_SEC);
            //frshnes_end_time=frshnes_strt_time + (usr_prms_rec.freshness_tmr_rem);
            rtc_frsh_strt_time = frshnes_strt_time;
            rtc_frsh_end_time = frshnes_end_time;
            nvm_parameter_write(NVM_DATA,NVM_FRSHNS_REM_STRT_TIME,read_len_from_nvm_idf(NVM_FRSHNS_REM_STRT_TIME,NVM_DATA),\
                    (uint8_t*)&frshnes_strt_time);
            nvm_parameter_write(NVM_DATA,NVM_FRSHNS_REM_END_TIME,read_len_from_nvm_idf(NVM_FRSHNS_REM_END_TIME,NVM_DATA),\
                    (uint8_t*)&frshnes_end_time);
            if(slp_state!=SLP_ENTERED)
            {
                os_timer_update_config(&fresh_nes_tmr_hndle,usr_prms_rec.freshness_tmr_rem*60*MIN_TO_MILISEC,0);
                //os_timer_update_config(&fresh_nes_tmr_hndle,usr_prms_rec.freshness_tmr_rem*MIN_TO_MILISEC,0);
            }
            rtc_frsh_exp =freshness_expired;
            nvm_parameter_write(NVM_DATA,NVM_FRESHNESS_EXPIRED,read_len_from_nvm_idf(NVM_FRESHNESS_EXPIRED,NVM_DATA),(uint8_t*)&freshness_expired);
            //os_timer_update_config(&fresh_nes_tmr_hndle,usr_prms_rec.freshness_tmr_rem*SEC_TO_MILLISEC,0);

        }
    }
    else
    {
        ESP_LOGW(TAG_SWB,"tm_nt_syncd_frsh_exp");
    }


}


//--------SWB_MESSAGE_IMPLEMENTATION--------

//uint8_t print_gen=0;
//extern uint16_t svn_rev_num;
//extern volatile uint32_t ble_count;
void send_periodic_data_swb()
{
#if 0
    print_gen++;
    if(print_gen>5)
    {
        extern volatile uint32_t print_gen_cnt;
        extern volatile uint32_t print_gen_srvr_cnt;
        extern volatile uint32_t  print_str_cnt; 
        extern volatile uint32_t print_set_cnt;
        extern volatile uint32_t Qdrp_prnt;
        extern volatile uint32_t mloc_fl;
        extern volatile int  flsh_data_cnt;
        extern volatile uint32_t ble_tx_err_cnt;
        extern volatile int prnt_ow_srvr;
        extern volatile uint32_t heap_fl;
        int free_heap_size = esp_get_free_heap_size();
        ESP_LOGW(TAG_PRNT_CNT,"GPt %d Gsp %d SPt %d SnPt %d  Qdp %d ocnt %d pos %d nc %d ws %d ltc %d wtc %d mlocFl %d hpFl %d rhp %d bleC %d mlscnt %d Rev_ %d",print_gen_cnt, print_gen_srvr_cnt,print_str_cnt,print_set_cnt,Qdrp_prnt,flsh_data_cnt,prnt_ow_srvr,nvm_cnt_chk(), ble_count, log_thread_opp_cnt(), ble_tx_err_cnt, mloc_fl, heap_fl,free_heap_size,ble_stop_start_cnt,msg_log_cnt,svn_rev_num);
        print_gen=0;
    }
#endif
    uint32_t nvm_cnt = nvm_cnt_chk_intr();
    ESP_LOGE(TAG_SWB,"nvm_ste_cnt: %d",nvm_cnt); 
    uint8_t calib_scs_flg;
    nvm_parameter_read(NVM_DATA,NVM_RECAL_SCS_FLG,read_len_from_nvm_idf(NVM_RECAL_SCS_FLG, NVM_DATA),(uint8_t*)&calib_scs_flg);
    if(esp_reset_reason()==ESP_RST_BROWNOUT|| esp_reset_reason() == ESP_RST_POWERON)
    {
        nvm_parameter_read(NVM_DATA,NVM_USER_CONSUMPTION_STRT_TIME,read_len_from_nvm_idf(NVM_USER_CONSUMPTION_STRT_TIME,NVM_DATA),(uint8_t*)&user_consumption_time);
    }
    else
    {
    
    user_consumption_time= rtc_us_cnsmptn_time;
    }
    nvm_parameter_read(NVM_DATA,NVM_SWB_PRE_VOLUME,read_len_from_nvm_idf(NVM_SWB_PRE_VOLUME, NVM_DATA),(uint8_t*)&pre_volume);
    time_t diff_last_used_time=0;
    uint16_t diff_cur_qty_level=0;
    uint8_t diff_x_axis=0;
    uint8_t diff_y_axis=0;
    uint8_t diff_z_axis=0;
    //uint8_t diff_bat_level=0;
    if(calib_scs_flg)
    {
        prdic_param.notify_on_change_only=0;
        if(prdic_param.periodic_time_sec!=0 || prdic_param.notify_on_change_only!=0)
        {
            s_con_periodic *cur_reading;
            xyz_angle read_angle;
            cur_reading=custom_os_malloc(sizeof(s_con_periodic));
            memset(cur_reading,0,sizeof(s_con_periodic));
            cur_reading->last_used_time=user_consumption_time;
            cur_reading->cur_qty_level =  pre_volume;//TBD:This value may changes when volume is less than 20.
            //cur_reading->cur_qty_level = (int)load_cell_get_value(UNIT); //TBD value changes when device was in activity state  
            //cur_reading->cur_qty_level=MAX_BOTTLE_VOLM; //for QA release work around
            get_xyz(&read_angle);
            cur_reading->x_axis = (int8_t)(read_angle.x_axis*100);
            cur_reading->y_axis = (int8_t)(read_angle.y_axis*100);
            cur_reading->z_axis = (int8_t)(read_angle.z_axis*100);
            cur_reading->bat_level=get_btry_lvl();
            cur_reading->btry_cnt_sts=get_chrge_stndby_sts();
            if(prdic_param.periodic_time_sec!=0 && prdic_param.notify_on_change_only==0)
            {
                container_periodic_notify((uint8_t*)cur_reading,CON_PERIODIC_STS,sizeof(s_con_periodic),0,NOTIFY,0);
            }
            else
            {
                diff_last_used_time=abs((prev_reading.last_used_time)-(cur_reading->last_used_time));
                diff_cur_qty_level=abs((prev_reading.cur_qty_level)-(cur_reading->cur_qty_level));
                diff_x_axis=abs((prev_reading.x_axis)-(cur_reading->x_axis));
                diff_y_axis=abs((prev_reading.y_axis)-(cur_reading->y_axis));
                diff_z_axis=abs((prev_reading.z_axis)-(cur_reading->x_axis));
                //diff_bat_level=abs((prev_reading.bat_level)-(cur_reading->bat_level));

                if((prev_reading.btry_cnt_sts!=cur_reading->btry_cnt_sts)||(diff_last_used_time>prdic_param.thresh_last_used_time)||(diff_cur_qty_level>prdic_param.thresh_water_level)|| (diff_x_axis>prdic_param.thresh_x_axis) ||(diff_y_axis>prdic_param.thresh_y_axis)||(diff_z_axis>prdic_param.thresh_z_axis)||(diff_last_used_time>prdic_param.thresh_btry_lvl))
                {
                    container_periodic_notify((uint8_t*)cur_reading,CON_PERIODIC_STS,sizeof(s_con_periodic),0,NOTIFY,0);

                }
            }
            memcpy(&prev_reading,&cur_reading, sizeof(s_con_periodic));
            custom_os_free(cur_reading);
            cur_reading=NULL;
        }
    }
}

uint8_t user_config_upd(controller_event_info*  usr_prms_events)
{
    time_t  usg_rem_start_time_1=0;
    time_t  usg_rem_end_time_1=0;
    time_t  frshns_rem_start_time_1=0;
    time_t  frshns_rem_end_time_1=0;
    uint8_t freshness_expired=0;
    user_param_config* usr_prms_rec_t = (user_param_config*)(usr_prms_events->pld.pld_ptr+4);
    //usr_prms_rec_t->snooze_interval=20;
    if(((usr_prms_rec_t->en_dis_alert_nofi & (1<<USG_ENDIS_BIT))>>USG_ENDIS_BIT)==1)
    {
        //if((usr_prms_rec_t->usage_remainder!=0 && usr_prms_rec.usage_remainder!= usr_prms_rec_t->usage_remainder)||((((usr_prms_rec_t->en_dis_alert_nofi & (1<<USG_ENDIS_BIT))>>USG_ENDIS_BIT)!=((usr_prms_rec.en_dis_alert_nofi & (1<<USG_ENDIS_BIT))>>USG_ENDIS_BIT)) && (usr_prms_rec_t->usage_remainder!=0)))
        if((usr_prms_rec_t->param_id&0X02))
        {
            if(read_time_sync_status())
            {
                usg_rem_start_time_1=get_time();
                /*usg_rem_end_time_1=usg_rem_start_time_1 + (usr_prms_rec_t->usage_remainder);
                  os_timer_update_config(&rmndr_tmr_hndl,usr_prms_rec_t->usage_remainder*SEC_TO_MILLISEC,0);*/
                usg_rem_end_time_1=usg_rem_start_time_1 + (usr_prms_rec_t->usage_remainder*MIN_TO_SEC);
                if(slp_state !=SLP_ENTERED)
                {
                    os_timer_update_config(&rmndr_tmr_hndl,usr_prms_rec_t->usage_remainder*MIN_TO_MILISEC,0); 
                }
                else
                {
                    ESP_LOGI(TAG_SWB,"usr_cnfg_slp_rmd_ignrd");
                }
                nvm_parameter_write(NVM_DATA,NVM_USG_REM_STRT_TIME,read_len_from_nvm_idf(NVM_USG_REM_STRT_TIME, NVM_DATA),(uint8_t*)&usg_rem_start_time_1);
                nvm_parameter_write(NVM_DATA,NVM_USG_REM_END_TIME,read_len_from_nvm_idf(NVM_USG_REM_END_TIME, NVM_DATA),(uint8_t*)&usg_rem_end_time_1);
                rtc_usg_remdr_strt_time=usg_rem_start_time_1;
                rtc_usg_remdr_end_time=usg_rem_end_time_1;
                printf(" RTC_usage_remainder_start_time %ld",rtc_usg_remdr_strt_time);
                printf(" RTC_usage_remainder_start_time %ld",rtc_usg_remdr_end_time);
            }
            else
            {
                ESP_LOGW(TAG_SWB,"tm_nt_syncd_usg_rm");

            }
        }
    }
    else 
    {
        os_timer_stop(&rmndr_tmr_hndl,0);
        ESP_LOGW(TAG_SWB,"usg_rm_nt_enbld");
   }
  if(((usr_prms_rec_t->en_dis_alert_nofi & (1<<CNST_GLW_ENDIS_BIT))>>CNST_GLW_ENDIS_BIT)==1)
  {
         if (bottle_led_not != 0)
                    const_glow_on(bottle_led_not & 0xFF,(bottle_led_not >> 8)& 0xFF, (bottle_led_not >> 16)& 0xFF);
          else
              const_glow_on(255,255, 0);
  }
  else
  {
    const_glow_off();
  }
#if 0 //it was handled in app side  
    if(usr_prms_rec_t->snooze_interval!=0 && usr_prms_rec.snooze_interval!= usr_prms_rec_t->snooze_interval)
    {
        usr_prms_rec.snooze_interval = usr_prms_rec_t->snooze_interval;
    }
    else if (usr_prms_rec_t->snooze_interval ==0 && usr_prms_rec.snooze_interval!= usr_prms_rec_t->snooze_interval)
    {
        usr_prms_rec.snooze_interval = DEFLT_SNZ_VAL;
        usr_prms_rec_t->snooze_interval = DEFLT_SNZ_VAL; //for query its handled
    } 
#endif
    //if((usr_prms_rec_t->freshness_tmr_rem!=0 && usr_prms_rec.freshness_tmr_rem!= usr_prms_rec_t->freshness_tmr_rem)||((((usr_prms_rec_t->en_dis_alert_nofi & (1<<FRESHNESS_ENDIS_BIT))>>FRESHNESS_ENDIS_BIT)!=((usr_prms_rec.en_dis_alert_nofi & (1<<FRESHNESS_ENDIS_BIT))>>FRESHNESS_ENDIS_BIT)) && (usr_prms_rec_t->freshness_tmr_rem!=0)))
    if((usr_prms_rec_t->param_id&0X04)&&((usr_prms_rec_t->en_dis_alert_nofi & (1<<FRESHNESS_ENDIS_BIT))>>FRESHNESS_ENDIS_BIT))
    {
        if(read_time_sync_status())
        {
            flag.frsh_ns_timer_flag=1;
            frshns_rem_start_time_1=get_time();
            frshns_rem_end_time_1=frshns_rem_start_time_1 + (usr_prms_rec_t->freshness_tmr_rem*60*MIN_TO_SEC);
            //frshns_rem_end_time_1=frshns_rem_start_time_1 + (usr_prms_rec_t->freshness_tmr_rem);
            rtc_frsh_strt_time=frshns_rem_start_time_1;
            rtc_frsh_end_time =frshns_rem_end_time_1;
            rtc_frsh_exp= freshness_expired;
            nvm_parameter_write(NVM_DATA,NVM_FRSHNS_REM_STRT_TIME,read_len_from_nvm_idf(NVM_FRSHNS_REM_STRT_TIME,NVM_DATA),(uint8_t*)&frshns_rem_start_time_1);
            nvm_parameter_write(NVM_DATA,NVM_FRSHNS_REM_END_TIME,read_len_from_nvm_idf(NVM_FRSHNS_REM_END_TIME,NVM_DATA),(uint8_t*)&frshns_rem_end_time_1);
            nvm_parameter_write(NVM_DATA,NVM_FRESHNESS_EXPIRED,read_len_from_nvm_idf(NVM_FRESHNESS_EXPIRED,NVM_DATA),(uint8_t*)&freshness_expired);
            if(slp_state != SLP_ENTERED)
            {
                os_timer_update_config(&fresh_nes_tmr_hndle,usr_prms_rec_t->freshness_tmr_rem*60*MIN_TO_MILISEC,0);
                //os_timer_update_config(&fresh_nes_tmr_hndle,usr_prms_rec_t->freshness_tmr_rem*MIN_TO_MILISEC,0);
            }
        }
        else
        {
            ESP_LOGW(TAG_SWB,"tm_nt_syncd_frsh_rm");
        }
    }

    if((((usr_prms_rec_t->en_dis_alert_nofi & (1<<SNOOZE_ENDIS_BIT))>>SNOOZE_ENDIS_BIT)==0) && ((usr_prms_rec_t->param_id &(1<<EN_DIS_ALERT_BIT))>>EN_DIS_ALERT_BIT==1) && (usr_prms_rec_t->param_id & 0X80))
    {
        os_timer_stop(&snze_tmr_hndl,0);
    }
    if((((usr_prms_rec_t->en_dis_alert_nofi & (1<<FRESHNESS_ENDIS_BIT))>>FRESHNESS_ENDIS_BIT)==0) && ((usr_prms_rec_t->param_id &(1<<EN_DIS_ALERT_BIT))>>EN_DIS_ALERT_BIT==1) && (usr_prms_rec_t->param_id & 0X04))
    {
        os_timer_stop(&fresh_nes_tmr_hndle,0);
    }

#if 0
    //handled using the global variable
    if((usr_prms_rec_t->en_dis_alert_nofi & (1<<0)) ==0)
    {
        // led remainder no need
        flag.led_rmdr_en_dis_flg=0;
    }
    if((usr_prms_rec_t->en_dis_alert_nofi & (1<<0)) ==1 && flag.led_rmdr_en_dis_flg==0)
    {
        flag.led_rmdr_en_dis_flg=1;
    }
    if(((usr_prms_rec_t->en_dis_alert_nofi & (1<<1))>>1) ==0)
    {
        //refill remaindr uder no notify 
        flag.refill_rmdr_en_dis_flg=0;
    }

    if(((usr_prms_rec_t->en_dis_alert_nofi & (1<<1))>>1) && flag.refill_rmdr_en_dis_flg==0)
    {
        flag.refill_rmdr_en_dis_flg=1;
    }
#endif
    //if((usr_prms_rec_t->inactive_time != 0 && usr_prms_rec.inactive_time!=usr_prms_rec_t->inactive_time) || usr_prms_rec.inactive_dur!= usr_prms_rec_t->inactive_dur)
    if((((usr_prms_rec_t->param_id & (1<<SLP_INACTIVE_BIT))>>SLP_INACTIVE_BIT)==1))
    {
        if(read_time_sync_status())
        {
            slp_state=SLP_RCVD;
            rtc_us_cnfg_slp_state=slp_state;
            nvm_parameter_write(NVM_DATA,USER_CONFIG_SLP_STATE,read_len_from_nvm_idf(USER_CONFIG_SLP_STATE,NVM_DATA),(uint8_t*)&slp_state);
            nvm_commit(NVM_DATA);
            //SLOW_RAM need to change
            //Once low battery deducted get this from the RTC RAM and commit it in NVM storage
            ESP_LOGW(TAG_SWB,"inact_tm %d",usr_prms_rec_t->inactive_time);
            controller_event_info alarm_event;
            alarm_event.pld.pld_ptr = custom_os_malloc(20);
            alarm_event.length = 4;
            memcpy(alarm_event.pld.pld_ptr,usr_prms_events->pld.pld_ptr,4);
            s_alarm_sch_cfg *alarm_sch_cfg_tmp;
            alarm_sch_cfg_tmp = (alarm_event.pld.pld_ptr)+4;
            alarm_sch_cfg_tmp->day_time = usr_prms_rec_t->inactive_time;
            alarm_sch_cfg_tmp->app_idx=0;
            alarm_sch_cfg_tmp->day_flag=0XFF;
            alarm_sch_cfg_tmp->app_id=1;
            alarm_sch_cfg_tmp->rly_id=0;
            alarm_sch_cfg_tmp->epoch_tm=0;
            alarm_sch_cfg_tmp->on_dur = usr_prms_rec_t->inactive_dur;
            uint8_t upt_cnt =alrm_sch_receive(&alarm_event);
            if(upt_cnt)
            {
                ESP_LOGW(TAG_SWB,"sch_rcvd");
                alrm_sch_copy_and_sort();
                alrm_sch_mngr_start_least_timer();
            }
        }
    }
    //usr_blnk_type_val_upd(usr_prms_rec_t->Blinking_type); // need to check the blik type also
    if(usr_prms_rec_t->uint_type != 0)
    { 
        // need to cheakc the uintflg also;
        // grams 
    }
    else
    {
        // val 1 - milliltre
    }
    // high temp and low temp is pending
    memcpy(&usr_prms_rec,usr_prms_rec_t,sizeof(user_param_config));
    store_config_param_to_nvm(usr_prms_rec); //nvm
    return 0;
}

void  store_config_param_to_nvm(user_param_config param)
{
    nvm_parameter_write(NVM_DATA,NVM_SLEEP_INACTIVE,read_len_from_nvm_idf(NVM_SLEEP_INACTIVE, NVM_DATA),(uint8_t*)&param.inactive_time);
    nvm_parameter_write(NVM_DATA,NVM_SLEEP_DURATION,read_len_from_nvm_idf(NVM_SLEEP_DURATION, NVM_DATA),(uint8_t*)&param.inactive_dur);
    nvm_parameter_write(NVM_DATA,NVM_USAGE_REMAINDER,read_len_from_nvm_idf(NVM_USAGE_REMAINDER, NVM_DATA),(uint8_t*)&param.usage_remainder);
    nvm_parameter_write(NVM_DATA,NVM_FRESHNESS_TMR_REM,read_len_from_nvm_idf(NVM_FRESHNESS_TMR_REM, NVM_DATA),(uint8_t*)&param.freshness_tmr_rem);
    nvm_parameter_write(NVM_DATA,NVM_EN_DIS_ALERT_NOFI,read_len_from_nvm_idf(NVM_EN_DIS_ALERT_NOFI, NVM_DATA),(uint8_t*)&param.en_dis_alert_nofi);
    nvm_parameter_write(NVM_DATA,NVM_REFILL_REM_UNDERLVL,read_len_from_nvm_idf(NVM_REFILL_REM_UNDERLVL, NVM_DATA),(uint8_t*)&param.refill_rem_underlvl);
    nvm_parameter_write(NVM_DATA,NVM_LOW_TEMP_THERS,read_len_from_nvm_idf(NVM_LOW_TEMP_THERS, NVM_DATA),(uint8_t*)&param.low_temp_thres);
    nvm_parameter_write(NVM_DATA,NVM_HIGH_TEMP_THRES,read_len_from_nvm_idf(NVM_HIGH_TEMP_THRES, NVM_DATA),(uint8_t*)&param.high_temp_thres);
    nvm_parameter_write(NVM_DATA,NVM_DEFAULT_SNOOZE_INTERVAL,read_len_from_nvm_idf(NVM_DEFAULT_SNOOZE_INTERVAL, NVM_DATA),\
            (uint8_t*)&param.snooze_interval);
    nvm_parameter_write(NVM_DATA,NVM_BLINKING_TYPE,read_len_from_nvm_idf( NVM_BLINKING_TYPE,NVM_DATA),(uint8_t*)&param.Blinking_type);
    nvm_parameter_write(NVM_DATA,NVM_REM_TYPE,read_len_from_nvm_idf(NVM_REM_TYPE, NVM_DATA),(uint8_t*)&param.rem_type);
    nvm_parameter_write(NVM_DATA,NVM_UINT_TYPE,read_len_from_nvm_idf(NVM_UINT_TYPE, NVM_DATA),(uint8_t*)&param.uint_type);
    nvm_parameter_write(NVM_DATA,NVM_PARAM_ID,read_len_from_nvm_idf(NVM_PARAM_ID,NVM_DATA),(uint8_t*)&param.param_id);
    nvm_parameter_write(NVM_DATA,NVM_DISPLAY_NAME_LEN,read_len_from_nvm_idf(NVM_DISPLAY_NAME_LEN, NVM_DATA),(uint8_t*)&param.disply_name_len);
    nvm_parameter_write(NVM_DATA,NVM_DISPLY_NAME,read_len_from_nvm_idf(NVM_DISPLY_NAME, NVM_DATA),param.disply_name);
    // need to store in array format and print
    ESP_LOGI(TAG_SWB,"NVM_WRT slp_inact_tm %d slp_inact_dur %d", param.inactive_time,param.inactive_dur);
    ESP_LOGI(TAG_SWB,"NVM_WRT usg_rm %d frsh_tmr_rm %d en_ds_alrt_nt %d",param.usage_remainder,param.freshness_tmr_rem,param.en_dis_alert_nofi);
    ESP_LOGI(TAG_SWB,"NVM_WRT rfl_rm_un_lvl %d lw_tmp_thrsh %d hi_tmp_thrsh %d",param.refill_rem_underlvl,param.low_temp_thres,param.high_temp_thres);
    ESP_LOGI(TAG_SWB,"NVM_WRT dflt_snz_intr %d Blnk_typ %d rm_typ %d unt_typ %d  prm_id %d  dsply_ln %d dsply_nam %s",param.snooze_interval,param.Blinking_type,param.rem_type,param.uint_type,param.param_id,param.disply_name_len,param.disply_name);

    nvm_commit(NVM_DATA);
}


void get_config_param_from_nvm(void)
{
    user_param_config param={0};
    nvm_parameter_read(NVM_DATA,NVM_SLEEP_INACTIVE,read_len_from_nvm_idf(NVM_SLEEP_INACTIVE, NVM_DATA),(uint8_t*)&param.inactive_time);
    nvm_parameter_read(NVM_DATA,NVM_SLEEP_DURATION,read_len_from_nvm_idf(NVM_SLEEP_DURATION, NVM_DATA),(uint8_t*)&param.inactive_dur);
    nvm_parameter_read(NVM_DATA,NVM_USAGE_REMAINDER,read_len_from_nvm_idf(NVM_USAGE_REMAINDER, NVM_DATA),(uint8_t*)&param.usage_remainder);
    nvm_parameter_read(NVM_DATA,NVM_FRESHNESS_TMR_REM,read_len_from_nvm_idf(NVM_FRESHNESS_TMR_REM,NVM_DATA),(uint8_t*)&param.freshness_tmr_rem);
    nvm_parameter_read(NVM_DATA,NVM_EN_DIS_ALERT_NOFI,read_len_from_nvm_idf(NVM_EN_DIS_ALERT_NOFI,NVM_DATA),(uint8_t*)&param.en_dis_alert_nofi);
    nvm_parameter_read(NVM_DATA,NVM_REFILL_REM_UNDERLVL,read_len_from_nvm_idf(NVM_REFILL_REM_UNDERLVL, NVM_DATA),(uint8_t*)&param.refill_rem_underlvl);
    nvm_parameter_read(NVM_DATA,NVM_LOW_TEMP_THERS,read_len_from_nvm_idf(NVM_LOW_TEMP_THERS, NVM_DATA),(uint8_t*)&param.low_temp_thres);
    nvm_parameter_read(NVM_DATA,NVM_HIGH_TEMP_THRES,read_len_from_nvm_idf(NVM_HIGH_TEMP_THRES, NVM_DATA),(uint8_t*)&param.high_temp_thres);
    nvm_parameter_read(NVM_DATA,NVM_DEFAULT_SNOOZE_INTERVAL,read_len_from_nvm_idf(NVM_DEFAULT_SNOOZE_INTERVAL, NVM_DATA),(uint8_t*)&param.snooze_interval);
    nvm_parameter_read(NVM_DATA,NVM_BLINKING_TYPE,read_len_from_nvm_idf(NVM_BLINKING_TYPE, NVM_DATA),(uint8_t*) &param.Blinking_type );
    nvm_parameter_read(NVM_DATA,NVM_REM_TYPE,read_len_from_nvm_idf(NVM_REM_TYPE, NVM_DATA),(uint8_t*) &param.rem_type);
    nvm_parameter_read(NVM_DATA,NVM_UINT_TYPE,read_len_from_nvm_idf(NVM_UINT_TYPE, NVM_DATA),(uint8_t*)&param.uint_type);
    nvm_parameter_read(NVM_DATA,NVM_PARAM_ID,read_len_from_nvm_idf(NVM_PARAM_ID,NVM_DATA),(uint8_t*)&param.param_id);
    nvm_parameter_read(NVM_DATA,NVM_DISPLAY_NAME_LEN,read_len_from_nvm_idf(NVM_DISPLAY_NAME_LEN, NVM_DATA),(uint8_t*)&param.disply_name_len);
    ESP_LOGW(TAG_SWB,"ds nam bfr nvm %s",param.disply_name);
    nvm_parameter_read(NVM_DATA,NVM_DISPLY_NAME,read_len_from_nvm_idf(NVM_DISPLY_NAME, NVM_DATA),param.disply_name);
    ESP_LOGI(TAG_SWB,"NVM slp_inactv_tm %d slp_inactv_dur %d", param.inactive_time,param.inactive_dur);
    ESP_LOGI(TAG_SWB,"NVM usg_rm %d frsh_tmr_rm %d en_dis_alrt_nt %d",param.usage_remainder,param.freshness_tmr_rem,param.en_dis_alert_nofi );
    ESP_LOGI(TAG_SWB,"NVM rfl_rm_un_lvl %d lw_tmp_thrsh %d hi_tmp_thrsh %d",param.refill_rem_underlvl,param.low_temp_thres,param.high_temp_thres);
    ESP_LOGI(TAG_SWB,"NVM dflt_snz_intr %d Blnk_typ %d rm_typ %d unt_typ %d  dsply_ln %d  dsply_nam %s ",param.snooze_interval,param.Blinking_type,param.rem_type,param.uint_type,param.disply_name_len,param.disply_name);

    memcpy(&usr_prms_rec,&param,sizeof(user_param_config));
    ESP_LOGW(TAG_SWB,"NVM Gl slp_inactve_time %d slp_inactv_dur %d",usr_prms_rec.inactive_time,usr_prms_rec.inactive_dur);
    ESP_LOGW(TAG_SWB,"NVM Gl usg_rmr %d frsh_tmr_rm %d en_dis_alrt_nt %d",usr_prms_rec.usage_remainder,usr_prms_rec.freshness_tmr_rem,usr_prms_rec.en_dis_alert_nofi );
    ESP_LOGW(TAG_SWB,"NVM Gl rfl_rm_un_lvl %d lw_tmp_thrsh %d hi_tmp_thrsh %d",usr_prms_rec.refill_rem_underlvl,usr_prms_rec.low_temp_thres,usr_prms_rec.high_temp_thres);
    ESP_LOGW(TAG_SWB,"NVM Gl dflt_snz_intr %d Blnk_typ %d rm_typ %d unt_typ %d  prm_id %d dsply_len %d  dsply_nam %s ",usr_prms_rec.snooze_interval,usr_prms_rec.Blinking_type,usr_prms_rec.rem_type,usr_prms_rec.uint_type,param.param_id,usr_prms_rec.disply_name_len,usr_prms_rec.disply_name);
}

void get_periodic_data()
{
    nvm_parameter_read(NVM_DATA,NVM_CON_PRD_TIME,read_len_from_nvm_idf(NVM_CON_PRD_TIME,NVM_DATA),(uint8_t*)&prdic_param.periodic_time_sec);
    nvm_parameter_read(NVM_DATA,NVM_NOTIFY_ON_CHANGE,read_len_from_nvm_idf(NVM_NOTIFY_ON_CHANGE,NVM_DATA),(uint8_t*)&prdic_param.notify_on_change_only);
    nvm_parameter_read(NVM_DATA,NVM_LAST_USED_TIME_THRESH,read_len_from_nvm_idf(NVM_LAST_USED_TIME_THRESH,NVM_DATA),(uint8_t*)&prdic_param.thresh_last_used_time);
    nvm_parameter_read(NVM_DATA,NVM_WATER_LVL_THRESH,read_len_from_nvm_idf(NVM_WATER_LVL_THRESH,NVM_DATA),(uint8_t*)&prdic_param.thresh_btry_lvl);
    nvm_parameter_read(NVM_DATA,NVM_BTRY_LVL_THRESH,read_len_from_nvm_idf(NVM_BTRY_LVL_THRESH,NVM_DATA),(uint8_t*)&prdic_param.thresh_btry_lvl);
    nvm_parameter_read(NVM_DATA,NVM_X_AXIS_THRESH,read_len_from_nvm_idf(NVM_X_AXIS_THRESH,NVM_DATA),(uint8_t*)&prdic_param.thresh_x_axis);
    nvm_parameter_read(NVM_DATA,NVM_Y_AXIS_THRESH,read_len_from_nvm_idf(NVM_Y_AXIS_THRESH,NVM_DATA),(uint8_t*)&prdic_param.thresh_y_axis);
    nvm_parameter_read(NVM_DATA,NVM_Z_AXIS_THRESH,read_len_from_nvm_idf(NVM_Z_AXIS_THRESH,NVM_DATA),(uint8_t*)&prdic_param.thresh_z_axis);

    ESP_LOGW(TAG_SWB," Gt cn_prd_sec %d ntfy_on_chng %d lst_usd_tm_thrsh %d wtr_lvl_thrsh %d btry_lvl_thrsh %d x_axs_thrsh %d y_axs_thrsh %d z_axs_thrsh %d",prdic_param.periodic_time_sec,prdic_param.notify_on_change_only,prdic_param.thresh_last_used_time ,prdic_param.thresh_water_level,prdic_param.thresh_btry_lvl,prdic_param.thresh_x_axis,prdic_param.thresh_y_axis,prdic_param.thresh_z_axis);

}

void recal_req_msg(controller_event_info *event)
{
    //int16_t ang_sts=0;
    //float empty_cont_weight; 
    //uint32_t full_cnt_weight=0;
    uint8_t trans_id =0, intf=0;
    //uint8_t offset_empty_cont=0;
    //uint8_t scale_empty_cont=1;
    //float scale_full_cont;

    s_con_recal_req *recal_req;
    s_con_recal_resp *recal_set_resp;

    trans_id=  (*(uint8_t *)event->pld.pld_ptr);
    intf =*(uint8_t *)(event->pld.pld_ptr+1);

    recal_req = (s_con_recal_req*)(event->pld.pld_ptr+4);//ptr+4
    recal_set_resp =custom_os_malloc(sizeof(s_con_recal_resp));
    switch(recal_req->cal_comd&0x03)
    {
        case CALIBRATION_EMPTY_CONTAINER:
#if 0
            HX711_set_scale(scale_empty_cont);
            HX711_set_offset(offset_empty_cont);
#ifndef HARDWARE_SIM
            empty_cont_weight= load_cell_get_value(VALUE);
            ang_sts =get_tilt_angle();
#else
            empty_cont_weight = EMP_CONT_WEIGHT_AVG;
            ang_sts = 7;
#endif
            final_offset = empty_cont_weight;
            ESP_LOGW(TAG_SWB,"ang_sts%d",ang_sts);
            //if(ang_sts < 20) standalone HW has angle issue , need to fix this 
            {
                // EMPTY CONTAINER OFFSET value will vary depend on the bottle quantity . this one
                // we need to determine initally for future comparsion 
                // in case value differ them go check accelermeter angle if any varaition then send bottle is unstable to app 

                ESP_LOGW(TAG_SWB,"calib st for emp cont. %f",final_offset);
                //if((empty_cont_weight >= EMP_CONT_WEIGHT_MIN) && (empty_cont_weight <= EMP_CONT_WEIGHT_MAX))
                {
                    ESP_LOGW(TAG_SWB," emp wt. %f",empty_cont_weight);
                    recal_set_resp->last_cal_cmd = recal_req->cal_comd & 0x07;
                    // recal_set_resp->last_cal_cmd |= (0x00 << 3)&0xDF;
                    recal_set_resp->last_cal_cmd_sts=0;
                    recal_set_resp->cal_ste=1;
                    ESP_LOGW(TAG_SWB,"cmd %d cmd_sts %d cal_ste %d",recal_set_resp->last_cal_cmd&0x07,recal_set_resp->last_cal_cmd_sts,recal_set_resp->cal_ste);
                    con_recal_req_set_response((uint8_t*)recal_set_resp,CON_RECAL_REQ,sizeof(s_con_recal_resp),trans_id,intf,0);

                }
#if 0
                else{
                    // Need to send responce to the app : TBD
                    ESP_LOGE(TAG_SWB,"empty container %f min %f max %f",empty_cont_weight,EMP_CONT_WEIGHT_MIN,EMP_CONT_WEIGHT_MAX);
                }
#endif
            }
#if 0
            else
            {
                recal_set_resp->last_cal_cmd = recal_req->cal_comd & 0x07;
                recal_set_resp->last_cal_cmd_sts=((1<<1)&0XDF);
                recal_set_resp->cal_ste=0;
                ESP_LOGW(TAG_SWB,"cmd %d cmd_sts %d cal_ste %d",recal_set_resp->last_cal_cmd&0x07,recal_set_resp->last_cal_cmd>>3,recal_set_resp->cal_ste);
                con_recal_req_set_response((uint8_t*)recal_set_resp,CON_RECAL_REQ,sizeof(s_con_recal_resp),trans_id,intf,0);


                ESP_LOGW(TAG_SWB, "Bottle is not in correct pos");
                uint32_t rem_notify = 0;
                rem_notify = 1 << REM_INVALID_BIT;
                nvm_parameter_write(NVM_DATA,SWB_NOTIFY_STS,read_len_from_nvm_idf(SWB_NOTIFY_STS, NVM_DATA),(uint8_t*)&rem_notify);
                nvm_commit(NVM_DATA);
                flag.invld_postion=0;

                //queue_event_send(UI_NTFY_FSM,INVALID_POS,NULL,0,IPC_THREAD_CONTEXT,PLD_NOT_PRESENT,IPC_PLD_FREE_NOT_REQ,notify_queue);
            }
#endif
            // need to handle for the  error scenerio
            break;

            HX711_tare( );
            recal_set_resp->last_cal_cmd = recal_req->cal_comd & 0x07;

            recal_set_resp->last_cal_cmd_sts=0;
            recal_set_resp->cal_ste=1;
            ESP_LOGW(TAG_SWB,"cmd %d cmd_sts %d cal_ste %d",recal_set_resp->last_cal_cmd&0x07,recal_set_resp->last_cal_cmd_sts,recal_set_resp->cal_ste);
            con_recal_req_set_response((uint8_t*)recal_set_resp,CON_RECAL_REQ,sizeof(s_con_recal_resp),trans_id,intf,0);
#endif
            ldcl_func[ldcl_cur_ste](EMT_CON_CAL_REQ);
            break;

        case CALIBRATION_FULL_CONTAINER:
#if 0
#ifndef HARDWARE_SIM
            full_cnt_weight = load_cell_get_value(VALUE);
            ang_sts=get_tilt_angle();
#else
            full_cnt_weight = FULL_CONT_WEIGHT_AVG;
            ang_sts = 7;
#endif
            ESP_LOGW(TAG_SWB,"calib for full con %f ang_sts%d",full_cnt_weight,ang_sts);
            //if(ang_sts < 20 )
            {
                ESP_LOGW(TAG_SWB,"full wt. ADC %f",full_cnt_weight);
                //if((full_cnt_weight >= FULL_CONT_WEIGHT_MIN) && (full_cnt_weight <= FULL_CONT_WEIGHT_MAX))
                {
                    scale_full_cont= (full_cnt_weight - final_offset)/MAX_BOTTLE_VOLM;
                    ESP_LOGW(TAG_SWB,"scale_full_cont == %f full_cnt_weight == %f final_offset == %f",scale_full_cont,full_cnt_weight,final_offset);
                    HX711_set_offset(final_offset);
                    HX711_set_scale(scale_full_cont);
#ifndef HARDWARE_SIM
                    full_cnt_weight = load_cell_get_value(UNIT);
#else
                    full_cnt_weight = MAX_BOTTLE_VOLM;
#endif
                    ESP_LOGW(TAG_SWB,"full wt. %f",full_cnt_weight);
                    ESP_LOGW(TAG_SWB,"ofset : %ld scale : %f meas. : %f",HX711_get_offset(),HX711_get_scale(),full_cnt_weight);
                    nvm_parameter_write(NVM_DATA,NVM_LOADCELL_SCALE,read_len_from_nvm_idf(NVM_LOADCELL_SCALE, NVM_DATA),(uint8_t*)&scale_full_cont);
                    nvm_parameter_write(NVM_DATA,NVM_LOADCELL_OFFSET,read_len_from_nvm_idf(NVM_LOADCELL_OFFSET, NVM_DATA),(uint8_t*)&final_offset);
                    //recal_set_resp->last_cal_cmd =(1) & 0x07;
                    recal_set_resp->last_cal_cmd = recal_req->cal_comd & 0x07;
                    //recal_set_resp->last_cal_cmd |= (0x00 << 3)&0xDF;
                    recal_set_resp->last_cal_cmd_sts = 0;
                    recal_set_resp->cal_ste=2;

                    ESP_LOGW(TAG_SWB,"cmd %d cmd_sts %d cal_ste %d",recal_set_resp->last_cal_cmd&0x07,recal_set_resp->last_cal_cmd>>3,recal_set_resp->cal_ste);

                    con_recal_req_set_response((uint8_t*)recal_set_resp,CON_RECAL_REQ,sizeof(s_con_recal_resp),trans_id,intf,0);
                    int cnt_weight = full_cnt_weight;
                    queue_event_send(CTRLR_THREAD,RECAL_SCS,(void*)cnt_weight,0,IPC_THREAD_CONTEXT,PLD_NOT_PRESENT,IPC_PLD_FREE_NOT_REQ,controller_queue);

                }
#if 0
                else{
                    // Need to send responce to the app : TBD
                    ESP_LOGE(TAG_SWB,"full container %f min %f max %f",full_cnt_weight,FULL_CONT_WEIGHT_MIN,FULL_CONT_WEIGHT_MAX);
                }
#endif

            }
#if 0
            else
            {
                recal_set_resp->last_cal_cmd = recal_req->cal_comd & 0x07;
                recal_set_resp->last_cal_cmd_sts=((1>>1)&0XDF);
                recal_set_resp->cal_ste=0;
                ESP_LOGW(TAG_SWB,"cmd %d cmd_sts %d cal_ste %d",recal_set_resp->last_cal_cmd&0x07,recal_set_resp->last_cal_cmd>>3,recal_set_resp->cal_ste);
                ESP_LOGW(TAG_SWB, "Bottle is not in correct pos");

                uint32_t rem_notify = 0;
                rem_notify = 1 << REM_INVALID_BIT;
                nvm_parameter_write(NVM_DATA,SWB_NOTIFY_STS,read_len_from_nvm_idf(SWB_NOTIFY_STS, NVM_DATA),(uint8_t*)&rem_notify);
                nvm_commit(NVM_DATA);
                flag.invld_postion=0;


                //queue_event_send(UI_NTFY_FSM,INVALID_POS,NULL,0,IPC_THREAD_CONTEXT,PLD_NOT_PRESENT,IPC_PLD_FREE_NOT_REQ,notify_queue);
            }

            break;

            set_cf_factor();
            full_cnt_weight=load_cell_get_value(VALUE);
            ESP_LOGW(TAG_SWB,"full cnt weight %u cf value %f ",full_cnt_weight,CF_FACTOR);
            full_cnt_weight = (full_cnt_weight * CF_FACTOR);
            ESP_LOGW(TAG_SWB,"after cf %u",full_cnt_weight);
            recal_set_resp->last_cal_cmd = recal_req->cal_comd & 0x07;
            recal_set_resp->last_cal_cmd_sts = 0;
            recal_set_resp->cal_ste=2;

            ESP_LOGW(TAG_SWB,"cmd %d cmd_sts %d cal_ste %d",recal_set_resp->last_cal_cmd&0x07,recal_set_resp->last_cal_cmd>>3,recal_set_resp->cal_ste);
            con_recal_req_set_response((uint8_t*)recal_set_resp,CON_RECAL_REQ,sizeof(s_con_recal_resp),trans_id,intf,0);
            uint32_t cnt_weight = full_cnt_weight;
            queue_event_send(CTRLR_THREAD,RECAL_SCS,(void*)cnt_weight,0,IPC_THREAD_CONTEXT,PLD_NOT_PRESENT,IPC_PLD_FREE_NOT_REQ,controller_queue);
#endif
#endif
            ldcl_func[ldcl_cur_ste](FUL_CON_CAL_REQ);
            break ;
        case CALIBRATION_STS:
            {
                ESP_LOGW(TAG_SWB,"calib last status");
                con_recal_req_set_response((uint8_t*)recal_set_resp,CON_RECAL_REQ,sizeof(s_con_recal_resp),trans_id,intf,0);
            }
            break;
        case CALIBERATION_SELF:
            {
                if(swb_curr_state==IDLE_STATE)
                {
                ESP_LOGW(TAG_SWB,"slf calib");
                ldcl_func[ldcl_cur_ste](EMT_CON_CAL_REQ);
                swb_curr_state=CAL_STATE;
                }
                else
                {
                s_con_recal_resp con_recal_resp_5={0};
                con_recal_resp_5.cal_ste=RECAL_FULL_COMPLETED;
                con_recal_resp_5.last_cal_cmd=1;
                con_recal_resp_5.last_cal_cmd_sts=7;
                memcpy(&recal_query,&con_recal_resp_5,sizeof(s_con_recal_resp));
                recal_upd_val(&con_recal_resp_5);
                con_recal_req_set_response((uint8_t*)&con_recal_resp_5,CON_RECAL_REQ,sizeof(s_con_recal_resp),trans_id,intf,0);
                }
            }
            break;

    }
    recal_upd_val(recal_set_resp);
    custom_os_free(recal_set_resp);
    recal_set_resp=NULL;
}

void snooze_interval_start(controller_event_info*  post_rem)
{
    ESP_LOGI(TAG_SWB," snz entrd %d ",usr_prms_rec.en_dis_alert_nofi);
    s_postpn_rem *postpn_rem;
    postpn_rem= (s_postpn_rem*)(post_rem->pld.pld_ptr+4);
    //if user set the snooze timer stop the remainder timer and start the remainder timer 
    time_t snze_rem_end_time=0;
    time_t snze_rem_strt_time=0;
    time_t  usg_rem_start_time=0;
    time_t  usg_rem_end_time=0;
    uint8_t freshness_expired=0;
    if(esp_reset_reason()==ESP_RST_BROWNOUT|| esp_reset_reason() == ESP_RST_POWERON)
    {
       nvm_parameter_read(NVM_DATA,NVM_FRESHNESS_EXPIRED,read_len_from_nvm_idf(NVM_FRESHNESS_EXPIRED,NVM_DATA),(uint8_t*)&freshness_expired); 
    }
    else
    {
    
    freshness_expired=rtc_frsh_exp;
    }
    if(((usr_prms_rec.en_dis_alert_nofi & (1<<SNOOZE_ENDIS_BIT))>>SNOOZE_ENDIS_BIT)==1)
    {
        if(freshness_expired!=1)
        {
            if(postpn_rem->postpone_remainder !=0 && postpn_rem->postpone_remainder!=255) // user seted  time
            {
                flag.snze_tmr_flag=1;
                os_timer_stop(&rmndr_tmr_hndl,0);
                if(read_time_sync_status())
                {
                snze_rem_strt_time=get_time();
                }
                snze_rem_end_time=snze_rem_strt_time + (postpn_rem->postpone_remainder*MIN_TO_SEC);
                //snze_rem_end_time=snze_rem_strt_time + (postpn_rem->postpone_remainder);
                rtc_snz_strt_time=snze_rem_strt_time;
                rtc_snz_end_time=snze_rem_end_time;
                nvm_parameter_write(NVM_DATA,SNOOZE_REM_STRT_TIME,read_len_from_nvm_idf(SNOOZE_REM_STRT_TIME, NVM_DATA),(uint8_t*)&snze_rem_strt_time);
                nvm_parameter_write(NVM_DATA,SNOOZE_REM_END_TIME,read_len_from_nvm_idf(SNOOZE_REM_STRT_TIME, NVM_DATA),(uint8_t*)&snze_rem_end_time);

                //os_timer_update_config(&snze_tmr_hndl,postpn_rem->postpone_remainder*MIN_TO_MILISEC,0);
                if(slp_state!=SLP_ENTERED)
                {
                    os_timer_update_config(&snze_tmr_hndl,postpn_rem->postpone_remainder*SEC_TO_MILLISEC,0);

                }
            }
            else if(postpn_rem->postpone_remainder == 255 )// dismiss
            {
                //no need to check the timer here no action need to check with team and conclude
                if( os_timer_is_active(&snze_tmr_hndl) != pdFALSE)
                {
                    os_timer_stop(&snze_tmr_hndl,0);
                    flag.snze_tmr_flag=0;
                }
            }
            else if(postpn_rem->postpone_remainder ==0 ) // default
            {
                if(usr_prms_rec.snooze_interval!=0)
                {
                    flag.snze_tmr_flag=1;
                    os_timer_stop(&rmndr_tmr_hndl,0);
                    if(read_time_sync_status())
                    {
                    snze_rem_strt_time=get_time();
                    }
                    snze_rem_end_time=snze_rem_strt_time + (usr_prms_rec.snooze_interval*MIN_TO_SEC);
                    //snze_rem_end_time=snze_rem_strt_time + (usr_prms_rec.snooze_interval);
                    usg_rem_start_time=snze_rem_end_time;
                    usg_rem_end_time = usg_rem_start_time+ (usr_prms_rec.usage_remainder*MIN_TO_SEC);

                    nvm_parameter_write(NVM_DATA,NVM_USG_REM_STRT_TIME,read_len_from_nvm_idf(NVM_USG_REM_STRT_TIME,NVM_DATA),(uint8_t*)&usg_rem_start_time);
                    nvm_parameter_write(NVM_DATA,NVM_USG_REM_END_TIME,read_len_from_nvm_idf(NVM_USG_REM_END_TIME,NVM_DATA),(uint8_t*)&usg_rem_end_time);
                    rtc_usg_remdr_strt_time=usg_rem_start_time;
                    rtc_usg_remdr_end_time=usg_rem_end_time;
                    rtc_snz_strt_time=snze_rem_strt_time;
                    rtc_snz_end_time=snze_rem_end_time;
                    nvm_parameter_write(NVM_DATA,SNOOZE_REM_STRT_TIME,read_len_from_nvm_idf(SNOOZE_REM_STRT_TIME,NVM_DATA),(uint8_t*)&snze_rem_strt_time);
                    nvm_parameter_write(NVM_DATA,SNOOZE_REM_END_TIME,read_len_from_nvm_idf(SNOOZE_REM_STRT_TIME,NVM_DATA),(uint8_t*)&snze_rem_end_time);
                    //here need to over write the usg reminder start and end time
                    if(slp_state!=SLP_ENTERED)
                    {
                        os_timer_update_config(&snze_tmr_hndl,usr_prms_rec.snooze_interval*MIN_TO_MILISEC,0);

                    }
                    //os_timer_update_config(&snze_tmr_hndl,usr_prms_rec.snooze_interval*SEC_TO_MILLISEC,0);
                }
            }
        }
        else
        {
            ESP_LOGW(TAG_SWB,"frshn_ignrd_snz"); 
        }
    }
}

void refill_connection_sts(controller_event_info *event)
{
    s_refill_sts *refill_sts;

    refill_sts  = (s_refill_sts*)(event->pld.pld_ptr+4);
    if((refill_sts->refill_cmd&0x3) == 0)
    {
        flag.refil_flag=1; 
        ESP_LOGW(TAG_SWB,"refl sted");
    }
    else if( (refill_sts->refill_cmd&0x03) ==1 )
    {

        ESP_LOGW(TAG_SWB,"ys usr refld");
        //sned the session data 
        // need to accept the current volume 
    }
    else
    {
        s_con_recal_resp con_recal_resp_5={0};//TBD - do or not 
        con_recal_resp_5.cal_ste=RECAL_NOT_COMPLED;
        con_recal_resp_5.last_cal_cmd=0;
        con_recal_resp_5.last_cal_cmd_sts=4;

        recal_upd_val(&con_recal_resp_5);
        Con_recal_req(0,CON_RECAL_REQ,sizeof(s_recal_query),0,NOTIFY,0);
        // 2 - invalid means extra weight detected so device send recalib request - inscase no conenctivity
        //device wait for connection and device moved to idle state - need to handle this case
        // Con_recal_req((uint8_t*)&recal_query,CON_RECAL_REQ,sizeof(s_recal_query),0,NOTIFY,0);


    }
}

void con_periodic(controller_event_info *event)
{
    memcpy(&prdic_param,(set_con_periodic_param*)(event->pld.pld_ptr+4),sizeof(set_con_periodic_param));
    store_container_periodic_data(prdic_param);
}
void dp_slp_for_travel()
{              
    ESP_LOGW(TAG_SWB,"dp_slp_trvl_mod");
   // deep_slp_entered=1;
    //rtc_dp_slp=deep_slp_entered;
    //nvm_parameter_write(NVM_DATA,NVM_DEEP_SLEEP_ENTERED,read_len_from_nvm_idf(NVM_DEEP_SLEEP_ENTERED,NVM_DATA),(uint8_t*)&deep_slp_entered);
    //nvm_commit(NVM_DATA);
    rtc_trv_slp=1;
    swb_curr_state=IDLE_STATE;
    if (((usr_prms_rec.en_dis_alert_nofi & (1<<CNST_GLW_ENDIS_BIT))>>CNST_GLW_ENDIS_BIT)==1)
    {
        if (bottle_led_not != 0)
            const_glow_on(bottle_led_not & 0xFF,(bottle_led_not >> 8)& 0xFF, (bottle_led_not >> 16)& 0xFF);
        else
            const_glow_on(255,255, 0);
    }
    else
    {
        dimmer_RGB_off();
    }
    //os_timer_update_config(&connectivity_on_state_tmr,CONNECTIVITY_ON_STATE_TIME,1);
    //esp_sleep_enable_ext0_wakeup(drv_pin.intr_1,0);
    int16_t pending_snze_rem_dur  = get_snooze_remainder_dur();
    int16_t pending_usg_rem_dur = get_usg_remainder_dur();
    int16_t pending_frshns_rem_dur = get_freshness_dur();
    time_t  user_config_slp_pending_dur_1 = 0;
    int16_t val = 0;
    uint32_t diff_t =0;
    ESP_LOGW(TAG_SWB,"pnd_frsh_rm_dur %d usg_rm_dur %d pnd_snz_rm_dur %d", pending_frshns_rem_dur,pending_usg_rem_dur,pending_snze_rem_dur);
    
    if(read_time_sync_status())
    {
        time_t curr_time  = get_time();
       
    }
    else
    {
        ESP_LOGI(TAG_SWB,"tm_nt_syn_slp_st_prc");
    }

    if(pending_frshns_rem_dur>0 && pending_usg_rem_dur>0)
    {
        if(pending_usg_rem_dur > pending_frshns_rem_dur)
        {
            val=pending_frshns_rem_dur-5; //offset
        }
        else
        {
            val=pending_usg_rem_dur-3;
        }
    }
    else
    {
        if(pending_frshns_rem_dur>0)
        {
            val = pending_frshns_rem_dur-5;
        }
        else if(pending_usg_rem_dur>0)
        {
            val = pending_usg_rem_dur-3;
        }
    }
    if(pending_snze_rem_dur>0)
    {
        if(val > pending_snze_rem_dur)
        {
            val = pending_snze_rem_dur-3;
        }
    }

    if(val > DEFAULT_SLP_PATTERN_DUR|| val==0||val > rem_dur)
    {
        if(rtc_tmr_wk==1|| rtc_ext_1==1)
        {
            val= rem_dur;
        }
        else
        {
            val=DEFAULT_SLP_PATTERN_DUR;
        }

    }
    ESP_LOGW(TAG_SWB," vl %d slp_st %d  usr_cnfg_pn_dr %ld rm_dur %d df_t %d",val,slp_state,user_config_slp_pending_dur_1,rem_dur,diff_t);
 
          esp_sleep_enable_ext1_wakeup(1ULL<<drv_pin.intr_1,0);
        esp_sleep_enable_timer_wakeup(val*1000000ULL);//this function have limitations so 1000000ULL-is used
         hibernate();
        get_wakeup_source(SLP_WKUP_DBL_INACT);

}
void rgb_led_configuration(controller_event_info *wifi_ble_events)
{

    uint8_t mode = (*(uint8_t*)(wifi_ble_events->pld.pld_ptr+4));
    uint8_t red = (*(uint8_t*)(wifi_ble_events->pld.pld_ptr+5));
    uint8_t green = (*(uint8_t*)(wifi_ble_events->pld.pld_ptr+6));
    uint8_t blue = (*(uint8_t*)(wifi_ble_events->pld.pld_ptr+7));
    uint8_t Time=(*(uint8_t*)(wifi_ble_events->pld.pld_ptr+8));
    uint8_t Pattern =(*(uint8_t*)(wifi_ble_events->pld.pld_ptr+9));
    uint8_t repeat =(*(uint8_t*)(wifi_ble_events->pld.pld_ptr+10));
    uint8_t preview =(*(uint8_t*)(wifi_ble_events->pld.pld_ptr+11));
    ESP_LOGW(TAG_SWB,"md %d rd %d gr %d bl %d Tim %d Pat %d rpt %d prv %d",mode,red,green,blue,Time,Pattern,repeat,preview);
    switch(mode)
    {
        case REMAINDER_LED:
            {
                remainder_not.mode=mode;
                remainder_not.red=red;
                remainder_not.blue=blue;
                remainder_not.green=green;
                remainder_not.time=Time;
                remainder_not.pattern =Pattern;
                remainder_not.repeats = repeat;
                remainder_led_not = ((uint64_t)remainder_not.repeats<<40)|((uint64_t)remainder_not.mode<<34)|((uint64_t)remainder_not.pattern<<32)|((uint64_t)remainder_not.time<<24)|((uint64_t)remainder_not.blue<<16)|((uint64_t)remainder_not.green<<8)|(uint64_t)remainder_not.red;
                ESP_LOGI(TAG_SWB,"rmdr_ld_nt wrt %llu",remainder_led_not);
                if(preview== 1)
                {

                    if (((usr_prms_rec.en_dis_alert_nofi & (1<<CNST_GLW_ENDIS_BIT))>>CNST_GLW_ENDIS_BIT)==1)
                    {
                        const_glow_off();
                    }
                    pattern((remainder_led_not & 0xFF) ,((remainder_led_not>>8)&0xFF),((remainder_led_not>>16)&0xFF),((remainder_led_not>>32)&0x03),((remainder_led_not>>40)&0xFF),((remainder_led_not>>24)&0xFF),0);


                }
                else
                {
                    nvm_parameter_write(NVM_DATA,NVM_REMAINDER_LED_NOT,read_len_from_nvm_idf(NVM_REMAINDER_LED_NOT,NVM_DATA),(uint8_t*)&remainder_led_not);
                    if (((usr_prms_rec.en_dis_alert_nofi & (1<<CNST_GLW_ENDIS_BIT))>>CNST_GLW_ENDIS_BIT)==1)
                    {
                        if (bottle_led_not != 0)
                            const_glow_on(bottle_led_not & 0xFF,(bottle_led_not >> 8)& 0xFF, (bottle_led_not >> 16)& 0xFF);
                        else
                            const_glow_on(255,255, 0);
                    } 
                }
            }
            break;
        case BATTERY_FULL_LED:
            {
                battery.mode=mode;
                battery.red=red;
                battery.blue=blue;
                battery.green=green;
                battery.time=Time;
                battery.pattern=Pattern;
                battery.repeats = repeat;
                battery_led_not =((uint64_t)battery.repeats<<40)|((uint64_t)battery.mode<<34)|((uint64_t)battery.pattern<<32)|((uint64_t)battery.time<<24)|((uint64_t)battery.blue<<16)|((uint64_t)battery.green<<8)|(uint64_t)battery.red;
                ESP_LOGI(TAG_SWB,"btry_ld_nt: %llu ",battery_led_not);
                if(preview== 1)
                {
                    if (((usr_prms_rec.en_dis_alert_nofi & (1<<CNST_GLW_ENDIS_BIT))>>CNST_GLW_ENDIS_BIT)==1)
                    {
                        const_glow_off();
                    }
                    pattern((battery_led_not & 0xFF) ,((battery_led_not>>8)&0xFF),((battery_led_not>>16)&0xFF),((battery_led_not>>32)&0x03),((battery_led_not>>40)&0xFF),((battery_led_not>>24)&0xFF),0);


                }
                else
                {
                    nvm_parameter_write(NVM_DATA,NVM_BATTERY_LED_NOT,read_len_from_nvm_idf(NVM_BATTERY_LED_NOT,NVM_DATA),(uint8_t*)&battery_led_not);
                    if (((usr_prms_rec.en_dis_alert_nofi & (1<<CNST_GLW_ENDIS_BIT))>>CNST_GLW_ENDIS_BIT)==1)
                    {
                        if (bottle_led_not != 0)
                            const_glow_on(bottle_led_not & 0xFF,(bottle_led_not >> 8)& 0xFF, (bottle_led_not >> 16)& 0xFF);
                        else
                            const_glow_on(255,255, 0);
                    }
                }

            }
            break;
        case UNDER_WATER_LVL_LED:
            { 
                container.mode=mode;
                container.red=red;
                container.blue=blue;
                container.green=green;
                container.time=Time;
                container.pattern=Pattern;
                container.repeats= repeat;
                container_led_not =((uint64_t)container.repeats<<40)|((uint64_t)container.mode<<34)|((uint64_t)container.pattern<<32)|((uint64_t)container.time<<24)|((uint64_t)container.blue<<16)|((uint64_t)container.green<<8)|(uint64_t)container.red;
                ESP_LOGI(TAG_SWB,"wtr_lvl: %llu ",container_led_not);
                if(preview== 1)
                {
                    if (((usr_prms_rec.en_dis_alert_nofi & (1<<CNST_GLW_ENDIS_BIT))>>CNST_GLW_ENDIS_BIT)==1)
                    {
                        const_glow_off();
                    }
                    pattern((container_led_not & 0xFF) ,((container_led_not>>8)&0xFF),((container_led_not>>16)&0xFF),((container_led_not>>32)&0x03),((container_led_not>>40)&0xFF),((container_led_not>>24)&0xFF),0);


                }

                else
                {
                    nvm_parameter_write(NVM_DATA,NVM_CONTAINER_LED_NOT,read_len_from_nvm_idf(NVM_CONTAINER_LED_NOT,NVM_DATA),(uint8_t*)&container_led_not);
                    if (((usr_prms_rec.en_dis_alert_nofi & (1<<CNST_GLW_ENDIS_BIT))>>CNST_GLW_ENDIS_BIT)==1)
                    {
                        if (bottle_led_not != 0)
                            const_glow_on(bottle_led_not & 0xFF,(bottle_led_not >> 8)& 0xFF, (bottle_led_not >> 16)& 0xFF);
                        else
                            const_glow_on(255,255, 0);
                    }
                }
            }
            break;
        case FRESHNESS_LED:
            {   freshness.mode=mode;
                freshness.red=red;
                freshness.blue=blue;
                freshness.green=green;
                freshness.time=Time;
                freshness.pattern=Pattern;
                freshness.repeats= repeat;
                freshness_led_not = (((uint64_t)freshness.repeats<<40)|((uint64_t)freshness.mode<<34)|((uint64_t)freshness.pattern<<32)|((uint64_t)freshness.time<<24)|((uint64_t)freshness.blue<<16)|((uint64_t)freshness.green<<8)|(uint64_t)freshness.red);
                ESP_LOGI(TAG_SWB,"frshns_ld_nt : %llu ",freshness_led_not); 
                if(preview== 1)
                {
                    if (((usr_prms_rec.en_dis_alert_nofi & (1<<CNST_GLW_ENDIS_BIT))>>CNST_GLW_ENDIS_BIT)==1)
                    {
                        const_glow_off();
                    }
                    pattern((freshness_led_not & 0xFF) ,((freshness_led_not>>8)&0xFF),((freshness_led_not>>16)&0xFF),((freshness_led_not>>32)&0x03),((freshness_led_not>>40)&0xFF),((freshness_led_not>>24)&0xFF),0);
                    ESP_LOGW(TAG_SWB,"enable disbale alert notify in freshness  %d", usr_prms_rec.en_dis_alert_nofi);


                }

                else
                {
                    nvm_parameter_write(NVM_DATA,NVM_FRESHNESS_LED_NOT,read_len_from_nvm_idf(NVM_FRESHNESS_LED_NOT,NVM_DATA),(uint8_t*)&freshness_led_not);
                    if (((usr_prms_rec.en_dis_alert_nofi & (1<<CNST_GLW_ENDIS_BIT))>>CNST_GLW_ENDIS_BIT)==1)
                    {
                        if (bottle_led_not != 0)
                            const_glow_on(bottle_led_not & 0xFF,(bottle_led_not >> 8)& 0xFF, (bottle_led_not >> 16)& 0xFF);
                        else
                            const_glow_on(255,255, 0);
                    }
                } 
            }
            break;

        case BATTERY_LOW_LED:
            {   battery_low.mode=mode;
                battery_low.red=red;
                battery_low.blue=blue;
                battery_low.green=green;
                battery_low.time=Time;
                battery_low.pattern=Pattern;
                battery_low.repeats = repeat;
                battery_low_led_not =((uint64_t)battery_low.repeats<<40)|((uint64_t)battery_low.mode<<34)|((uint64_t)battery_low.pattern<<32)|((uint64_t)battery_low.time<<24)|((uint64_t)battery_low.blue<<16)|((uint64_t)battery_low.green<<8)|(uint64_t)battery_low.red;
                ESP_LOGI(TAG_SWB,"btry_lw_ld_nt : %llu ",battery_low_led_not);
                if(preview== 1)
                {
                    if (((usr_prms_rec.en_dis_alert_nofi & (1<<CNST_GLW_ENDIS_BIT))>>CNST_GLW_ENDIS_BIT)==1)
                    {
                        const_glow_off();
                    }
                    pattern((battery_low_led_not & 0xFF) ,((battery_low_led_not>>8)&0xFF),((battery_low_led_not>>16)&0xFF),((battery_low_led_not>>32)&0x03),((battery_low_led_not>>40)&0xFF),((battery_low_led_not>>24)&0xFF),0);
                    ESP_LOGW(TAG_SWB,"enable disbale alert notify in btry lw  %d", usr_prms_rec.en_dis_alert_nofi);


                }
                else
                {
                    nvm_parameter_write(NVM_DATA,NVM_BATTERY_LOW_LED_NOT,read_len_from_nvm_idf(NVM_BATTERY_LOW_LED_NOT,NVM_DATA),(uint8_t*)&battery_low_led_not);
                    if (((usr_prms_rec.en_dis_alert_nofi & (1<<CNST_GLW_ENDIS_BIT))>>CNST_GLW_ENDIS_BIT)==1)
                    {
                        if (bottle_led_not != 0)
                            const_glow_on(bottle_led_not & 0xFF,(bottle_led_not >> 8)& 0xFF, (bottle_led_not >> 16)& 0xFF);
                        else
                            const_glow_on(255,255, 0);
                    }
                }
            }
            break;
        case SNOOZE_LED:
            { 
                snz.mode=mode;
                snz.red=red;
                snz.blue=blue;
                snz.green=green;
                snz.time=Time;
                snz.pattern=Pattern;
                snz.repeats= repeat;
                snz_led_not =((uint64_t)snz.repeats<<40)|((uint64_t)snz.mode<<34)|((uint64_t)snz.pattern<<32)|((uint64_t)snz.time<<24)|((uint64_t)snz.blue<<16)|((uint64_t)snz.green<<8)|(uint64_t)snz.red;
                ESP_LOGI(TAG_SWB,"snz %llu",snz_led_not);
                if(preview== 1)
                {
                    if (((usr_prms_rec.en_dis_alert_nofi & (1<<CNST_GLW_ENDIS_BIT))>>CNST_GLW_ENDIS_BIT)==1)
                    {
                        const_glow_off();
                    }
                    pattern((snz_led_not & 0xFF) ,((snz_led_not>>8)&0xFF),((snz_led_not>>16)&0xFF),((snz_led_not>>32)&0x03),((snz_led_not>>40)&0xFF),((snz_led_not>>24)&0xFF),0);


                }
                else
                {
                    nvm_parameter_write(NVM_DATA,NVM_SNZ_NOT,read_len_from_nvm_idf(NVM_SNZ_NOT,NVM_DATA),(uint8_t*)&snz_led_not);
                    if (((usr_prms_rec.en_dis_alert_nofi & (1<<CNST_GLW_ENDIS_BIT))>>CNST_GLW_ENDIS_BIT)==1)
                    {
                        if (bottle_led_not != 0)
                            const_glow_on(bottle_led_not & 0xFF,(bottle_led_not >> 8)& 0xFF, (bottle_led_not >> 16)& 0xFF);
                        else
                            const_glow_on(255,255, 0);
                    }
                }
            }
            break;

        case ERROR_DETECT_LED:
            {
                error_det.mode=mode;
                error_det.red=red;
                error_det.blue=blue;
                error_det.green=green;
                error_det.time=Time;
                error_det.pattern=Pattern;
                error_det.repeats= repeat;
                error_detect_led_not =((uint64_t)error_det.repeats<<40)|((uint64_t)error_det.mode<<34)|((uint64_t)error_det.pattern<<32)|((uint64_t)error_det.time<<24)|((uint64_t)error_det.blue<<16)|((uint64_t)error_det.green<<8)|(uint64_t)error_det.red;
                if(preview== 1)
                {
                    if (((usr_prms_rec.en_dis_alert_nofi & (1<<CNST_GLW_ENDIS_BIT))>>CNST_GLW_ENDIS_BIT)==1)
                    {
                        const_glow_off();
                    }
                    pattern((error_detect_led_not & 0xFF) ,((error_detect_led_not>>8)&0xFF),((error_detect_led_not>>16)&0xFF),((error_detect_led_not>>32)&0x03),((error_detect_led_not>>40)&0xFF),((error_detect_led_not>>24)&0xFF),0);


                }
                else
                {
                    nvm_parameter_write(NVM_DATA,NVM_ERROR_DETECT_LED_NOT,read_len_from_nvm_idf(NVM_ERROR_DETECT_LED_NOT,NVM_DATA),(uint8_t*)&error_detect_led_not);
                    if (((usr_prms_rec.en_dis_alert_nofi & (1<<CNST_GLW_ENDIS_BIT))>>CNST_GLW_ENDIS_BIT)==1)
                    {
                        if (bottle_led_not != 0)
                            const_glow_on(bottle_led_not & 0xFF,(bottle_led_not >> 8)& 0xFF, (bottle_led_not >> 16)& 0xFF);
                        else
                            const_glow_on(255,255, 0);
                    }
                }

            }
            break;
        case BOTTLE_GLW_LED:
            {
                bottle_led.mode=mode;
                bottle_led.red=red;
                bottle_led.blue=blue;
                bottle_led.green=green;
                bottle_led.time=0;
                bottle_led.pattern=0;
                bottle_led.repeats= 0;
                bottle_led_not = (bottle_led.mode<<24)|(bottle_led.blue<<16)|(bottle_led.green<<8)|bottle_led.red;
                ESP_LOGI(TAG_SWB,"btl %d",bottle_led_not);

                if(preview== 1)
                {
                    if (((usr_prms_rec.en_dis_alert_nofi & (1<<CNST_GLW_ENDIS_BIT))>>CNST_GLW_ENDIS_BIT)==1)
                    {
                        const_glow_off();
                    }
                    const_glow_on(bottle_led_not & 0xFF,(bottle_led_not >> 8)& 0xFF, (bottle_led_not >> 16)& 0xFF);


                }
                else
                {
                    nvm_parameter_write(NVM_DATA,NVM_BOTTLE_LED_NOT,read_len_from_nvm_idf(NVM_BOTTLE_LED_NOT,NVM_DATA),(uint8_t*)&bottle_led_not);
                    if (((usr_prms_rec.en_dis_alert_nofi & (1<<CNST_GLW_ENDIS_BIT))>>CNST_GLW_ENDIS_BIT)==1)
                    {
                        if (bottle_led_not != 0)
                            const_glow_on(bottle_led_not & 0xFF,(bottle_led_not >> 8)& 0xFF, (bottle_led_not >> 16)& 0xFF);
                        else
                            const_glow_on(255,255, 0);
                    } 
                }
            }
            break; 


    }
    nvm_commit(NVM_DATA);
}
void rgb_led_query(usr_led_config * config_param)
{
    nvm_parameter_read(NVM_DATA,NVM_REMAINDER_LED_NOT,read_len_from_nvm_idf(NVM_REMAINDER_LED_NOT,NVM_DATA),(uint8_t*)&remainder_led_not);
    remainder_not.mode=(remainder_led_not>>34)& 0x3F;
    remainder_not.red=remainder_led_not & 0xFF;
    remainder_not.green=(remainder_led_not>>8)& 0xFF;
    remainder_not.blue=(remainder_led_not>>16)&0xFF;
    remainder_not.time=(remainder_led_not>>24)& 0xFF;
    remainder_not.pattern =(remainder_led_not>>32)&0x03;
    remainder_not.repeats=(remainder_led_not>>40)&0xFF;
    memcpy(&config_param[0],&remainder_not,sizeof(usr_led_config));
    ESP_LOGW(TAG_SWB,"qyrmd %d rd %d gr %d bl %d tim %d pat %d rpt %d",remainder_not.mode,remainder_not.red, remainder_not.green,remainder_not.blue,remainder_not.time,remainder_not.pattern,remainder_not.repeats);
    nvm_parameter_read(NVM_DATA,NVM_BATTERY_LED_NOT,read_len_from_nvm_idf(NVM_BATTERY_LED_NOT,NVM_DATA),(uint8_t*)&battery_led_not);
    battery.mode=(battery_led_not>>34)& 0x3F;
    battery.red=battery_led_not & 0xFF;
    battery.green=(battery_led_not>>8)& 0xFF;
    battery.blue=(battery_led_not>>16)&0xFF;
    battery.time=(battery_led_not>>24)& 0xFF;
    battery.pattern =(battery_led_not>>32)&0x03;
    battery.repeats = (battery_led_not>>40)&0xFF;
    memcpy(&config_param[1],&battery,sizeof(usr_led_config));
    ESP_LOGW(TAG_SWB,"qybtry %d rd %d gr %d bl %d tim %d pat %d rpt %d",battery.mode,battery.red, battery.green,battery.blue,battery.time,battery.pattern,battery.repeats);
    nvm_parameter_read(NVM_DATA,NVM_CONTAINER_LED_NOT,read_len_from_nvm_idf(NVM_CONTAINER_LED_NOT,NVM_DATA),(uint8_t*)&container_led_not);
    container.mode=(container_led_not>>34)& 0x3F;
    container.red=container_led_not & 0xFF;
    container.green=(container_led_not>>8)& 0xFF;
    container.blue=(container_led_not>>16)&0xFF;
    container.time=(container_led_not>>24)& 0xFF;
    container.pattern =(container_led_not>>32)&0x03;
    container.repeats=(container_led_not>>40)&0xFF;
    memcpy(&config_param[2],&container,sizeof(usr_led_config));
    ESP_LOGW(TAG_SWB,"qycnt %d rd %d gr %d bl %d tim %d pat %d rpt %d",container.mode,container.red, container.green,container.blue,container.time,container.pattern,container.repeats);
    nvm_parameter_read(NVM_DATA,NVM_FRESHNESS_LED_NOT,read_len_from_nvm_idf(NVM_FRESHNESS_LED_NOT,NVM_DATA),(uint8_t*)&freshness_led_not);
    freshness.mode=(freshness_led_not>>34)& 0x3F;
    freshness.red=freshness_led_not & 0xFF;
    freshness.green=(freshness_led_not>>8)& 0xFF;
    freshness.blue=(freshness_led_not>>16)&0xFF;
    freshness.time=(freshness_led_not>>24)& 0x03;
    freshness.pattern =(freshness_led_not>>32)&0x03;
    freshness.repeats=(freshness_led_not>>40)&0xFF;
    memcpy(&config_param[3],&freshness,sizeof(usr_led_config));
    ESP_LOGW(TAG_SWB,"qyfrsh %d rd %d gr %d bl %d tim %d pat %d rpt %d",freshness.mode,freshness.red, freshness.green,freshness.blue,freshness.time,freshness.pattern,freshness.repeats);
    nvm_parameter_read(NVM_DATA,NVM_BATTERY_LOW_LED_NOT,read_len_from_nvm_idf(NVM_BATTERY_LOW_LED_NOT,NVM_DATA),(uint8_t*)&battery_low_led_not);
    battery_low.mode=(battery_low_led_not>>34)& 0x3F;
    battery_low.red=battery_low_led_not & 0xFF;
    battery_low.green=(battery_low_led_not>>8)& 0xFF;
    battery_low.blue=(battery_low_led_not>>16)&0xFF;
    battery_low.time=(battery_low_led_not>>24)& 0xFF;
    battery_low.pattern =(battery_low_led_not>>32)&0x03;
    battery_low.repeats=(battery_low_led_not>>40)&0xFF;
    memcpy(&config_param[4],&battery_low,sizeof(usr_led_config));
    ESP_LOGW(TAG_SWB,"qybtrylw %d rd %d gr %d bl %d tim %d pat %d rpt %d",battery_low.mode,battery_low.red, battery_low.green,battery_low.blue,battery_low.time,battery_low.pattern,battery_low.repeats);
    nvm_parameter_read(NVM_DATA,NVM_SNZ_NOT,read_len_from_nvm_idf(NVM_SNZ_NOT,NVM_DATA),(uint8_t*)&snz_led_not);
    snz.mode=(snz_led_not>>34)& 0x3F;
    snz.red=snz_led_not & 0xFF;
    snz.green=(snz_led_not>>8)& 0xFF;
    snz.blue=(snz_led_not>>16)&0xFF;
    snz.time=(snz_led_not>>24)& 0xFF;
    snz.pattern =(snz_led_not>>32)&0x03;
    snz.repeats =(snz_led_not>>40)&0xFF;
    memcpy(&config_param[5],&snz,sizeof(usr_led_config));
    ESP_LOGW(TAG_SWB,"qysnz %d rd %d gr %d bl %d tim %d pat %d rpt %d",snz.mode,snz.red, snz.green,snz.blue,snz.time,snz.pattern,snz.repeats);

    nvm_parameter_read(NVM_DATA,NVM_ERROR_DETECT_LED_NOT,read_len_from_nvm_idf(NVM_ERROR_DETECT_LED_NOT,NVM_DATA),(uint8_t*)&error_detect_led_not);

    error_det.mode=(error_detect_led_not>>34)&0x3F;
    error_det.red=error_detect_led_not &0xFF;
    error_det.green=(error_detect_led_not>>8)& 0xFF;
    error_det.blue=(error_detect_led_not>>16)&0xFF;
    error_det.time=(error_detect_led_not>>24)&0xFF;
    error_det.pattern=(error_detect_led_not>>32)& 0x03;
    error_det.repeats=(error_detect_led_not>>40)&0xFF;
    memcpy(&config_param[6],&error_det,sizeof(usr_led_config));
    ESP_LOGW(TAG_SWB,"qyueer %d rd %d gr %d bl %d tim %d pat %d rpt %d",error_det.mode,error_det.red, error_det.green,error_det.blue,error_det.time,error_det.pattern,error_det.repeats);

    nvm_parameter_read(NVM_DATA,NVM_BOTTLE_LED_NOT,read_len_from_nvm_idf(NVM_BOTTLE_LED_NOT,NVM_DATA),(uint8_t*)&bottle_led_not);
    bottle_led.mode=(bottle_led_not>>24)& 0xFF;
    bottle_led.red=bottle_led_not & 0xFF;
    bottle_led.green=(bottle_led_not>>8)& 0xFF;
    bottle_led.blue=(bottle_led_not>>16)&0xFF;
    bottle_led.time=0;
    bottle_led.pattern =0;
    bottle_led.repeats=0;
    memcpy(&config_param[7],&bottle_led,sizeof(usr_led_config));
    ESP_LOGW(TAG_SWB,"qybtl %d rd %d gr %d bl %d tim %d pat %d rpt %d",bottle_led.mode,bottle_led.red, bottle_led.green,bottle_led.blue,bottle_led.time,bottle_led.pattern,bottle_led.repeats);

}

    void  user_query(user_param_config *config_param)
{
    memcpy(config_param,&usr_prms_rec,sizeof(user_param_config));
}

void  periodic_query(user_param_config *prdic_param_query)
{
    //recalib_need_or_not
    //uint8_t calib_scs_flg;
    //nvm_parameter_read(NVM_DATA,NVM_RECAL_SCS_FLG,read_len_from_nvm_idf(NVM_RECAL_SCS_FLG, NVM_DATA),(uint8_t*)&calib_scs_flg);
    if(esp_reset_reason()==ESP_RST_BROWNOUT|| esp_reset_reason() == ESP_RST_POWERON)
    {
    nvm_parameter_read(NVM_DATA,NVM_USER_CONSUMPTION_STRT_TIME,read_len_from_nvm_idf(NVM_USER_CONSUMPTION_STRT_TIME,NVM_DATA),(uint8_t*)&user_consumption_time);
        
    }
    else
    {
    
    user_consumption_time =rtc_us_cnsmptn_time;
    }
    nvm_parameter_read(NVM_DATA,NVM_SWB_PRE_VOLUME,read_len_from_nvm_idf(NVM_SWB_PRE_VOLUME, NVM_DATA),(uint8_t*)&pre_volume);
    

    s_con_periodic *cur_reading;
    xyz_angle read_angle;
    cur_reading=custom_os_malloc(sizeof(s_con_periodic));
    cur_reading->last_used_time=user_consumption_time;
    cur_reading->cur_qty_level=pre_volume;
    get_xyz(&read_angle);
    cur_reading->x_axis = (int8_t)(read_angle.x_axis*100);
    cur_reading->y_axis = (int8_t)(read_angle.y_axis*100);
    cur_reading->z_axis = (int8_t)(read_angle.z_axis*100);
    cur_reading->bat_level=get_btry_lvl();
    cur_reading->btry_cnt_sts=get_chrge_stndby_sts();
    memcpy(prdic_param_query,cur_reading,sizeof(s_con_periodic));
}


void store_container_periodic_data(set_con_periodic_param prdic_param)
{
    nvm_parameter_write(NVM_DATA,NVM_CON_PRD_TIME,read_len_from_nvm_idf(NVM_CON_PRD_TIME,NVM_DATA),(uint8_t*)&prdic_param.periodic_time_sec);
    nvm_parameter_write(NVM_DATA,NVM_NOTIFY_ON_CHANGE,read_len_from_nvm_idf(NVM_NOTIFY_ON_CHANGE,NVM_DATA),(uint8_t*)&prdic_param.notify_on_change_only);
    nvm_parameter_write(NVM_DATA,NVM_LAST_USED_TIME_THRESH,read_len_from_nvm_idf(NVM_LAST_USED_TIME_THRESH,NVM_DATA),(uint8_t*)&prdic_param.thresh_last_used_time);
    nvm_parameter_write(NVM_DATA,NVM_WATER_LVL_THRESH,read_len_from_nvm_idf(NVM_WATER_LVL_THRESH,NVM_DATA),(uint8_t*)&prdic_param.thresh_water_level);
    nvm_parameter_write(NVM_DATA,NVM_X_AXIS_THRESH,read_len_from_nvm_idf(NVM_X_AXIS_THRESH,NVM_DATA),(uint8_t*)&prdic_param.thresh_x_axis);
    nvm_parameter_write(NVM_DATA,NVM_Y_AXIS_THRESH,read_len_from_nvm_idf(NVM_Y_AXIS_THRESH,NVM_DATA),(uint8_t*)&prdic_param.thresh_y_axis);
    nvm_parameter_write(NVM_DATA,NVM_Z_AXIS_THRESH,read_len_from_nvm_idf(NVM_Z_AXIS_THRESH,NVM_DATA),(uint8_t*)&prdic_param.thresh_z_axis);
    nvm_parameter_write(NVM_DATA,NVM_BTRY_LVL_THRESH,read_len_from_nvm_idf(NVM_BTRY_LVL_THRESH,NVM_DATA),(uint8_t*)&prdic_param.thresh_btry_lvl);

    ESP_LOGW(TAG_SWB,"str cn_prd_sc %d ntfy_on_chng %d lst_usd_tm_thrsh %d wtr_lvl_thrsh %d btry_lvl_thsh %d x_axs_thrsh %d y_axis_thrsh %d z_axs_thrsh %d",prdic_param.periodic_time_sec,prdic_param.notify_on_change_only,prdic_param.thresh_last_used_time ,prdic_param.thresh_water_level,prdic_param.thresh_btry_lvl,prdic_param.thresh_x_axis,prdic_param.thresh_y_axis,prdic_param.thresh_z_axis);
}


void  recal_req_query(s_recal_query *pld)
{
    s_recal_query recal_qry={0};
    s_con_recal_resp con_recal_resp_6={0};
    nvm_parameter_read(NVM_DATA,NVM_RECALIB_STATUS,read_len_from_nvm_idf(NVM_RECALIB_STATUS,NVM_DATA),(uint8_t*)&con_recal_resp_6);
    ESP_LOGW(TAG_SWB,"Q_NVM_RD:lst_cl_cmd %d lst_cl_cmd_sts %d cl_ste %d",con_recal_resp_6.last_cal_cmd&0x07,con_recal_resp_6.last_cal_cmd_sts&0xFF,con_recal_resp_6.cal_ste);
    //NVM TODO
    if(con_recal_resp_6.cal_ste == RECAL_FULL_COMPLETED)
    {
        recal_qry.recal_req= 0; 
    }
    else
    {
        recal_qry.recal_req=1;
    }
    if(con_recal_resp_6.cal_ste == RECAL_EMP_COMPLETED ||  con_recal_resp_6.cal_ste == RECAL_FULL_COMPLETED)
    {
        con_recal_resp_6.last_cal_cmd_sts=0;
    }
    else
    {
        con_recal_resp_6.last_cal_cmd_sts = 4; //FB //recal_req
    }
    recal_qry.last_cal_cmd= con_recal_resp_6.last_cal_cmd;//[2:0];
    recal_qry.last_cal_cmd_sts=con_recal_resp_6.last_cal_cmd_sts;//[7:0];
    recal_qry.cal_ste=con_recal_resp_6.cal_ste; 
    memcpy(pld,&recal_qry,sizeof(s_recal_query));
}



void get_session_data(uint8_t *get_session_data)
{
    memcpy(get_session_data,&cont_ses_data,sizeof(cont_ses_data));
}


void recal_upd_val(s_con_recal_resp  *ptr)
{
    s_con_recal_resp con_recal_resp_7={0};
    memcpy(&con_recal_resp_7,ptr,sizeof(s_con_recal_resp));
    ESP_LOGW(TAG_SWB,"updtd_lst_cl_cmd %d last_cl_cmd_sts %d cl_ste %d",con_recal_resp_7.last_cal_cmd&0x07,con_recal_resp_7.last_cal_cmd_sts&0xFF,con_recal_resp_7.cal_ste);
    nvm_parameter_write(NVM_DATA,NVM_RECALIB_STATUS,read_len_from_nvm_idf(NVM_RECALIB_STATUS,NVM_DATA),(uint8_t*)&con_recal_resp_7);
}

void con_cap_query(cont_cap_info_query  *con_query)
{
    cont_cap_info_query  con_cblty; 
    con_cblty.Accelerometer=1;
    con_cblty.tilt_sensor=0;
    con_cblty.find_my_bottle_feature=0;
    con_cblty.rbg_led_support_sts=1;
    con_cblty.vibrator_support_sts=0;
    con_cblty.buzzer_support_sts=0;
    con_cblty.tap_input_support_sts=0;
    con_cblty.name_display_support_sts=0;
    con_cblty.button_input_support_sts=1;
    con_cblty.recharge_battery_support_sts=1;
    con_cblty.load_cell_sensor_support_sts=1;
    con_cblty.us_sensor_support_sts=0;
    con_cblty.gps_support_sts=0;
    con_cblty.bottle_type=1; //normla btry type
    con_cblty.wireless_charging_support_sts=0;
    con_cblty.temp_sts=0;
    con_cblty.con_cpcty=750;//ml
    con_cblty.btry_rat=300;// mAh 
    memcpy(con_query,&con_cblty,sizeof(cont_cap_info_query));
}

// after reset this function handle the pending process
void check_pending_remdrs_process()
{
    time_t  usg_rem_start_time=0;
    time_t  usg_rem_end_time=0;
    time_t  frshns_rem_start_time=0;
    time_t  frshns_rem_end_time=0;
    time_t  snooze_rem_strt_time=0;
    time_t  snooze_rem_end_time=0;
    uint8_t freshness_expired=0;

    if(esp_reset_reason()==ESP_RST_BROWNOUT|| esp_reset_reason() == ESP_RST_POWERON) // it will update the last boot or not TBD
    {
    nvm_parameter_read(NVM_DATA,NVM_USG_REM_END_TIME,read_len_from_nvm_idf(NVM_USG_REM_END_TIME,NVM_DATA),(uint8_t*)&usg_rem_end_time);
        nvm_parameter_read(NVM_DATA,NVM_USG_REM_STRT_TIME,read_len_from_nvm_idf(NVM_USG_REM_STRT_TIME,NVM_DATA),(uint8_t*)&usg_rem_start_time);
        nvm_parameter_read(NVM_DATA,NVM_FRSHNS_REM_STRT_TIME,read_len_from_nvm_idf(NVM_FRSHNS_REM_STRT_TIME,NVM_DATA),(uint8_t*)&frshns_rem_start_time);
        nvm_parameter_read(NVM_DATA,NVM_FRSHNS_REM_END_TIME,read_len_from_nvm_idf(NVM_FRSHNS_REM_END_TIME,NVM_DATA),(uint8_t*)&frshns_rem_end_time);
        nvm_parameter_read(NVM_DATA,SNOOZE_REM_STRT_TIME,read_len_from_nvm_idf(SNOOZE_REM_STRT_TIME,NVM_DATA),(uint8_t*)&snooze_rem_strt_time);
        nvm_parameter_read(NVM_DATA,SNOOZE_REM_END_TIME,read_len_from_nvm_idf(SNOOZE_REM_STRT_TIME,NVM_DATA),(uint8_t*)&snooze_rem_end_time);
        nvm_parameter_read(NVM_DATA,NVM_FRESHNESS_EXPIRED,read_len_from_nvm_idf(NVM_FRESHNESS_EXPIRED,NVM_DATA),(uint8_t*)&freshness_expired);
        
    }
    else
    {
        
        usg_rem_start_time=rtc_usg_remdr_strt_time;
        usg_rem_end_time=rtc_usg_remdr_end_time;
        frshns_rem_start_time=rtc_frsh_strt_time;
        frshns_rem_end_time=rtc_frsh_end_time;
        snooze_rem_strt_time=rtc_snz_strt_time;
        snooze_rem_end_time=rtc_snz_end_time;
        freshness_expired= rtc_frsh_exp;
        ESP_LOGW(TAG_SWB,"usg strt %ld usg end %ld",rtc_usg_remdr_strt_time,rtc_usg_remdr_end_time);
    }
    ESP_LOGW(TAG_SWB,"usg_rm_strt_tm %ld  usg_rm_end_tm %ld frshn_strt_tm %ld frshn_end_tm %ld",usg_rem_start_time,usg_rem_end_time,frshns_rem_start_time,frshns_rem_end_time );

    reminders_tmr_stop();
    if(read_time_sync_status())
    {
        time_t curr_time=get_time();
        ESP_LOGW(TAG_SWB," cr_tm %ld snz_strt_time %ld snz_nd_tm %ld",curr_time,snooze_rem_strt_time,snooze_rem_end_time);
        ESP_LOGW(TAG_SWB,"frsh_exp %d",freshness_expired);
        if(freshness_expired!=1)
        { 
            if((curr_time > snooze_rem_end_time) && ((usr_prms_rec.en_dis_alert_nofi & (1<<USG_ENDIS_BIT))>>USG_ENDIS_BIT))
            {
                ESP_LOGW(TAG_SWB,"snz nt avl in wkup");
                if(curr_time > usg_rem_end_time)
                {
                    if((usr_prms_rec.usage_remainder!=0) && (slp_state != SLP_ENTERED))
                    {
                        //queue_event_send(UI_NTFY_FSM,RMNDR_TMR_EXPRY,NULL,0,IPC_THREAD_CONTEXT,PLD_NOT_PRESENT,IPC_PLD_FREE_NOT_REQ,notify_queue);   //Need or not need to check TBD
                        //flag.rmndr_tmr_flag =1; 
                        usg_rem_start_time=get_time();
                        usg_rem_end_time = usg_rem_start_time+ (usr_prms_rec.usage_remainder*MIN_TO_SEC);
                        //usg_rem_end_time = usg_rem_start_time+ (usr_prms_rec.usage_remainder);
                        rtc_usg_remdr_strt_time=usg_rem_start_time;
                        rtc_usg_remdr_end_time=usg_rem_end_time;
                        nvm_parameter_write(NVM_DATA,NVM_USG_REM_STRT_TIME,read_len_from_nvm_idf(NVM_USG_REM_STRT_TIME,NVM_DATA),(uint8_t*)&usg_rem_start_time);
                        nvm_parameter_write(NVM_DATA,NVM_USG_REM_END_TIME,read_len_from_nvm_idf(NVM_USG_REM_END_TIME,NVM_DATA),(uint8_t*)&usg_rem_end_time);
                        os_timer_update_config(&rmndr_tmr_hndl,usr_prms_rec.usage_remainder*MIN_TO_MILISEC,0); // update with user variable 
                        //here we missed the reminders in sleep period - how to manage that
                        //notify need or not - TBD
                    }

                }
                else if(curr_time < usg_rem_end_time)
                {
                    ESP_LOGW(TAG_SWB,"prcs_rm_nd_tm %ld",usg_rem_end_time);
                    time_t pending_usg_rem_time = (usg_rem_end_time-curr_time);//secs
                    //nvm_parameter_write(NVM_DATA,NVM_USAGE_REMAINDER,read_len_from_nvm_idf(NVM_USAGE_REMAINDER),(uint8_t*)&pending_usg_rem_time);  - need or not need to check
                    ESP_LOGW(TAG_SWB,"pnd_usg_rm_tm %ld",pending_usg_rem_time);
                    if(pending_usg_rem_time!=0 && slp_state !=SLP_ENTERED)
                    {
                        os_timer_update_config(&rmndr_tmr_hndl,pending_usg_rem_time*SEC_TO_MILLISEC,0); // update with user variable 
                    }
                }
                else if (curr_time == usg_rem_end_time)
                {
                    ESP_LOGW(TAG_SWB," cr tm eql to rm_nd_tm %ld",usg_rem_end_time);
                    if((usr_prms_rec.usage_remainder!=0)&&(slp_state != SLP_ENTERED))
                    {
                        //flag.rmndr_tmr_flag =1;
                        usg_rem_start_time=get_time();
                        usg_rem_end_time = usg_rem_start_time+ (usr_prms_rec.usage_remainder*MIN_TO_SEC);
                        //usg_rem_end_time = usg_rem_start_time+ (usr_prms_rec.usage_remainder);
                        rtc_usg_remdr_strt_time=usg_rem_start_time;
                        rtc_usg_remdr_end_time=usg_rem_end_time;
                        nvm_parameter_write(NVM_DATA,NVM_USG_REM_STRT_TIME,read_len_from_nvm_idf(NVM_USG_REM_STRT_TIME,NVM_DATA),(uint8_t*)&usg_rem_start_time);

                        nvm_parameter_write(NVM_DATA,NVM_USG_REM_END_TIME,read_len_from_nvm_idf(NVM_USG_REM_END_TIME,NVM_DATA),(uint8_t*)&usg_rem_end_time);
                         os_timer_update_config(&rmndr_tmr_hndl,usr_prms_rec.usage_remainder*MIN_TO_MILISEC,0); // update with user variable 
                    }
                    queue_event_send(CTRLR_THREAD,RMNDR_TMR_EXPRY,NULL,0,IPC_THREAD_CONTEXT,PLD_NOT_PRESENT,IPC_PLD_FREE_NOT_REQ,controller_queue);
                }
                else
                {
                    ESP_LOGW(TAG_SWB,"nt a vld usg tm");
                }
            }
            else if((curr_time < snooze_rem_end_time && usr_prms_rec.snooze_interval!=0) && ((usr_prms_rec.en_dis_alert_nofi & (1<<SNOOZE_ENDIS_BIT))>>SNOOZE_ENDIS_BIT) && (slp_state!=SLP_ENTERED))
            {
                time_t pending_sznooze_rem_time = (snooze_rem_end_time-curr_time); //secs
                os_timer_update_config(&snze_tmr_hndl,pending_sznooze_rem_time*SEC_TO_MILLISEC,0);
            }
            else if((curr_time == snooze_rem_end_time) && ((usr_prms_rec.en_dis_alert_nofi & (1<<SNOOZE_ENDIS_BIT))>>SNOOZE_ENDIS_BIT))
            {
                queue_event_send(CTRLR_THREAD,SNZ_TMR_EXPRY,NULL,0,IPC_THREAD_CONTEXT,PLD_NOT_PRESENT,IPC_PLD_FREE_NOT_REQ,controller_queue);
            }
        }
        if(((usr_prms_rec.en_dis_alert_nofi & (1<<FRESHNESS_ENDIS_BIT))>>FRESHNESS_ENDIS_BIT))
        {
            if((curr_time > frshns_rem_end_time) && (usr_prms_rec.freshness_tmr_rem!=0) && freshness_expired==0)
            {
                ESP_LOGW(TAG_SWB,"frsh_tmr_exp_in_pnd_rm");
                reminders_tmr_stop();
                uint8_t freshness_expired=1;
                rtc_frsh_exp=freshness_expired;
                nvm_parameter_write(NVM_DATA,NVM_FRESHNESS_EXPIRED,read_len_from_nvm_idf(NVM_FRESHNESS_EXPIRED,NVM_DATA),(uint8_t*)&freshness_expired);
                uint32_t rem_notify = 0;
                rem_notify = 1 << REM_FRESHNESS_BIT;
                rtc_swb_ntfy = 1<< REM_FRESHNESS_BIT;
                nvm_parameter_write(NVM_DATA,SWB_NOTIFY_STS,read_len_from_nvm_idf(SWB_NOTIFY_STS, NVM_DATA),(uint8_t*)&rem_notify);
                 Con_notify_sts((uint8_t*)&rem_notify,CON_NOTIFY_STS,sizeof(rem_notify),0,NOTIFY,0);
                //nvm_commit(NVM_DATA);

            }
            else if(curr_time < frshns_rem_end_time)
            {
                ESP_LOGW(TAG_SWB,"prcs_frsh_cur_tm  %ld\n  prcs_frsh_rm_nd_tm %ld\n",curr_time,frshns_rem_end_time);
                //time_t pending_frshns_rem_time = ((frshns_rem_end_time-curr_time)/60);
                time_t pending_frshns_rem_time = (frshns_rem_end_time-curr_time);
                //nvm_parameter_write(NVM_DATA,NVM_FRESHNESS_TMR_REM,read_len_from_nvm_idf(NVM_FRESHNESS_TMR_REM ),(uint8_t*)&pending_frshns_rem_time); - Need to check need or not
                //
                if(pending_frshns_rem_time!=0  && slp_state!=SLP_ENTERED)
                {
                    uint8_t freshness_expired=0;
                    rtc_frsh_exp=freshness_expired;
                    nvm_parameter_write(NVM_DATA,NVM_FRESHNESS_EXPIRED,read_len_from_nvm_idf(NVM_FRESHNESS_EXPIRED,NVM_DATA),(uint8_t*)&freshness_expired);
                    os_timer_update_config(&fresh_nes_tmr_hndle,pending_frshns_rem_time*SEC_TO_MILLISEC,0); // update with user variable
                }

            }
            else if(curr_time == frshns_rem_end_time)
            {
                ESP_LOGW(TAG_SWB," cr_tm_eql frsh_rm_nd_tm %ld",usg_rem_end_time);
                reminders_tmr_stop();
                uint8_t freshness_expired=1;
                rtc_frsh_exp=freshness_expired;
                nvm_parameter_write(NVM_DATA,NVM_FRESHNESS_EXPIRED,read_len_from_nvm_idf(NVM_FRESHNESS_EXPIRED,NVM_DATA),(uint8_t*)&freshness_expired);
               //nvm_commit(NVM_DATA);
                queue_event_send(CTRLR_THREAD,FRESH_NES_TMR_EXPRY,NULL,0,IPC_THREAD_CONTEXT,PLD_NOT_PRESENT,IPC_PLD_FREE_NOT_REQ,controller_queue);
            }
            else
            {
                ESP_LOGW(TAG_SWB,"invld frsh_tm");

            }
        }
        //nvm_commit(NVM_DATA);
        if(esp_reset_reason()==ESP_RST_BROWNOUT|| esp_reset_reason() == ESP_RST_POWERON)
        {
        nvm_parameter_read(NVM_DATA,NVM_CONSUMP_STRT_TIME,read_len_from_nvm_idf(NVM_CONSUMP_STRT_TIME,NVM_DATA),(uint8_t*)&consum_strt_time);
        nvm_parameter_read(NVM_DATA,NVM_CONSUMP_STOP_TIME,read_len_from_nvm_idf(NVM_CONSUMP_STOP_TIME,NVM_DATA),(uint8_t*)&consum_stop_time);
        }
        else
        {
        
        consum_strt_time=rtc_cnsmptn_strt_time;
        consum_stop_time=rtc_cnsmptn_stp_time;
        }
        ESP_LOGW(TAG_SWB,"cnsptn strt tm  sync %ld",consum_strt_time);
        ESP_LOGW(TAG_SWB,"cnsptn stp tm sync  %ld",consum_stop_time);
    }
    else
    {
        ESP_LOGW(TAG_SWB,"tm nt syncd in pndng prcs");
    }
}


void check_pending_sleep_process()
{
    //idle thread handles the pending sleep mode actions hence it was commanded
    /* if(slp_state!=NO_SLP_PROCESS) // nvm read handled in ctrl state handler
       {
       pending_user_config_sleep_process();
       }*/
}
void btry_adc_periodic_start()
{
#if 0
    if(get_chrge_stndby_sts()==CHARGER_NOT_CONNECTED)
    {
        os_timer_update_config(&btry_tmr_hndle,BAT_PRDIC_TMR,0);
        ESP_LOGW(TAG_SWB,"btry vlt per tmr st");//after power off also this issue occurs 
        // Need to check the chrager ic init states 
    }
    else
    {
        //charger connected no actions
        os_timer_update_config(&btry_tmr_hndle,BAT_PRDIC_TMR,0);
    }
#endif
        printf(" btry timer start\n");
        os_timer_update_config(&btry_tmr_hndle,BAT_PRDIC_TMR,0);
}

void reminders_tmr_stop()
{
    //once device goes to sleep stop all the running timer
    os_timer_stop(&rmndr_tmr_hndl,0);
    os_timer_stop(&snze_tmr_hndl,0);
    os_timer_stop(&fresh_nes_tmr_hndle,0);

}
void sleep_mode_actions()
{

    if(charger_state != CHARGE_CONNECTED)
       { 
        slp_state=SLP_ENTERED;
        rtc_us_cnfg_slp_state=slp_state;
        nvm_parameter_write(NVM_DATA,USER_CONFIG_SLP_STATE,read_len_from_nvm_idf(USER_CONFIG_SLP_STATE,NVM_DATA),(uint8_t*)&slp_state);
        //SLOW_RAM need to change
        //Once low battery deducted get this from the RTC RAM and commit it in NVM storage
        //nvm_commit(NVM_DATA);
        //store the slp strt and end data in nvm or store the data in RTC (its mainly used for deep sleep mode,in light sleep.after wakeup datas are in RAM mem)
        uint16_t value =(usr_prms_rec.inactive_dur*MIN_TO_SEC);
        ESP_LOGW(TAG_SWB,"slp dur in sec %d",value);
        uint8_t ret = esp_sleep_enable_timer_wakeup(value*1000000ULL);//this function have limitations so 1000000ULL-is used  
        reminders_tmr_stop();
        dimmer_RGB_off();
        
        //esp_sleep_enable_ext0_wakeup(CHARGER_PIN,0);
       // esp_sleep_enable_ext1_wakeup((1ULL<<drv_pin.intr_2),0);
       esp_sleep_enable_ext1_wakeup((1ULL<<AND_PIN),0);
       rtc_us_slp_wk=1;
        if(ret==ESP_OK)
        {
            ESP_LOGW(TAG_SWB,"w/u enble ret succ %d",ret);
        }
        //uint8_t rett = esp_light_sleep_start();
         hibernate(); //enter deep sleep mode
        /*if(rett ==  ESP_OK)
          {
          ESP_LOGW(TAG_SWB,"slp mode enter succ %d",ret);
          }*/
        get_wakeup_source(WAKEUP_BY_USER_CONFIG_SLEEP);

    }

    if(charger_state == CHARGE_CONNECTED)
    {
        ESP_LOGW(TAG_SWB," slp_chrg_bfr");
        time_t curr_time =get_time();
        time_t remain_sleep_dur=(slp_sch_end_time-curr_time);
        if(remain_sleep_dur!=0 && remain_sleep_dur > 0)
        {
            //pattern(0,255,0,CIRCULAR_PATTERN,3,65,0);
            uint8_t ret = esp_sleep_enable_timer_wakeup(remain_sleep_dur*1000000ULL);
            //esp_sleep_enable_ext0_wakeup(BUTTON_PIN,0); //interrupt trigggred when goes to high
            //esp_sleep_enable_ext1_wakeup((1ULL<<drv_pin.intr_2),0);
            esp_sleep_enable_ext1_wakeup((1ULL<<AND_PIN),1);
            rtc_us_slp_wk=1;
            custom_os_timer_create(&fresh_start_tmr_hlr,4000,&deep_sleep_timer_callback,"frsh start deep sleep",0,1,0);

        }
        get_wakeup_source(WAKEUP_BY_USER_CONFIG_SLEEP);
    }



}

void update_slp_mode_sts(void)
{
    nvm_parameter_read(NVM_DATA,NVM_DEV_IN_SLEEP,read_len_from_nvm_idf(NVM_DEV_IN_SLEEP, NVM_DATA),(uint8_t*)&dev_in_sleep_mode);
}


void get_wakeup_source(uint8_t timer_wakeup_source)
{
    esp_sleep_wakeup_cause_t wakeup_reason;
    wakeup_reason = esp_sleep_get_wakeup_cause();
    ESP_LOGW(TAG_SWB,"wkup src %d",timer_wakeup_source);
    switch(wakeup_reason)
    {
        case ESP_SLEEP_WAKEUP_EXT0 : 
            {
                ESP_LOGI(TAG_SWB,"1 sst %d ",timer_wakeup_source);
                if(timer_wakeup_source==WAKEUP_BY_PATTERN_SLP_TIME)
                {
                    //real_tick = esp_timer_get_time()/1000;
                    real_tick=rtc_time_get() / 150000;
                    real_time = prv_time + rem_dur;
                    uint32_t tick_diff = real_tick - prev_tick;
                    uint32_t time_diff = real_time - prv_time;
                    ESP_LOGI(TAG_SWB,"tck in milli %u ",tick_diff);
                    tick_diff = tick_diff /1000;
                    ESP_LOGI(TAG_SWB,"tck in milli %u ",tick_diff);
                    uint32_t tik_time_diff = abs(time_diff-tick_diff);
                    if(tick_diff == time_diff)
                    {
                        ESP_LOGI(TAG_SWB,"tck nd tm r sam");
                    }
                    else if (abs(tick_diff - time_diff)>0)
                    {
                        swb_restart_time_check(tick_diff - time_diff);
                        ESP_LOGI(TAG_SWB,"tck nd tm r nt sam");
                    }
                    ESP_LOGI(TAG_SWB,"esp tmr %ld %ld %d %d %d %d",real_time,prv_time,real_tick,prev_tick,tick_diff,time_diff);
                }
                if(timer_wakeup_source == FRESH_START)
                {
                    if(get_chrge_value()==CHARGE_PIN_CONNECTED)
                    {
                        ESP_LOGI(TAG_SWB,"chrg cnnct in frsh slp");
                        pattern(0,255,0,CIRCULAR_PATTERN,3,65,0);
                        //portDISABLE_INTERRUPTS();
                        esp_sleep_enable_ext0_wakeup(CHARGER_PIN,1);
                        esp_sleep_enable_ext1_wakeup(1ULL<<AND_PIN,0);
                        custom_os_timer_create(&fresh_start_tmr_hlr,2000,&deep_sleep_timer_callback,"frsh start deep sleep",0,1,0);
                        //esp_deep_sleep_start();
                    }
                    if(get_chrge_value()==CHARGE_PIN_NOT_CONNECTED)
                    {
                        put_dev_into_sleep_mode();
                    }
                    //put_dev_into_sleep_mode();
                    //os_timer_update_config(&deep_sleep_nf_handle,5000,1);
                }
                //need to check the activity interrupt is triggered or not

                    nvm_parameter_read(NVM_DATA,NVM_DEEP_SLEEP_ENTERED,read_len_from_nvm_idf(NVM_DEEP_SLEEP_ENTERED,NVM_DATA),(uint8_t*)&deep_slp_entered);
                    if(deep_slp_entered==1)
                    {
                        deep_slp_entered=2;
                        //indicate charging then put the dev again into sleep mode
                        nvm_parameter_write(NVM_DATA,NVM_DEEP_SLEEP_ENTERED,read_len_from_nvm_idf(NVM_DEEP_SLEEP_ENTERED,NVM_DATA),(uint8_t*)&deep_slp_entered);
                        //nvm_commit(NVM_DATA);
                        pattern(0,255,0,CIRCULAR_PATTERN,3,75,0);
                        ESP_LOGI(TAG_SWB,"dp slp entrd nd wke up by chrgr intrpt\n");
                        esp_sleep_enable_ext0_wakeup(CHARGER_PIN,1);
                        esp_deep_sleep_start();
                        os_timer_update_config(&deep_sleep_nf_handle,SHUTDOWN_TIME,1);
                    }
                    else if (deep_slp_entered==2)
                    {
                        deep_slp_entered=1;
                        nvm_parameter_write(NVM_DATA,NVM_DEEP_SLEEP_ENTERED,read_len_from_nvm_idf(NVM_DEEP_SLEEP_ENTERED,NVM_DATA),(uint8_t*)&deep_slp_entered);
                        //nvm_commit(NVM_DATA);
                        dimmer_RGB_off();
                        ESP_LOGI(TAG_SWB,"dp slp entrd nd wke up by chrgr 2 intrpt\n");
                        //portDISABLE_INTERRUPTS();
                        esp_sleep_enable_ext0_wakeup(CHARGER_PIN,0);
                        //esp_sleep_enable_ext1_wakeup(1ULL<<drv_pin.intr_2,1);
                        //   hibernate();
                        esp_deep_sleep_start();
                        get_wakeup_source(NO_SLEEP); 
                    }
                    ESP_LOGW(TAG_SWB,"W/u RTC_IO_ACT_INRP_R_CHRG_INTR"); 
                }
                break;
                case ESP_SLEEP_WAKEUP_EXT1 :
                {
                    ESP_LOGI(TAG_SWB,"2 sst");
                    
                    if(rtc_slp_flg==1)
                    {
                    real_tick = esp_rtc_get_time_us()/1000;
                    real_time = get_time();
                    uint32_t tick_diff = (real_tick - prev_tick)/1000;
                    rem_dur=tick_diff;
                    uint32_t time_diff = real_time - prv_time;
                    ESP_LOGI(TAG_SWB,"tick in s %u ",tick_diff);
                    
                    if(tick_diff == time_diff)
                    {
                        ESP_LOGI(TAG_SWB,"tck and tm r sam");
                    }
                    else if (abs(tick_diff - time_diff)>0)
                    {
                        swb_restart_time_check(tick_diff- time_diff);
                        ESP_LOGI(TAG_SWB,"tck and tm r nt sam");
                     }
                    rtc_slp_flg=0;
                    ESP_LOGI(TAG_SWB,"esp tmr %ld %ld %d %d %d %d",real_time,prv_time,real_tick,prev_tick,tick_diff,time_diff);
                    if(timer_wakeup_source == WAKEUP_BY_PATTERN_SLP_TIME )
                    {
                        rem_dur=DEFAULT_SLP_PATTERN_DUR - tick_diff;
                        rtc_ext_1=1;
                        ESP_LOGW(TAG_SWB,"W/u Ptrn_slp_act %d %ld",rem_dur,ticks_bfr);
                        rtc_ptrn_slp_wk=0;
                    }
                    if(timer_wakeup_source ==  WAKEUP_US_TMR)
                    {
                        rem_dur=DEFAULT_SLP_PATTERN_DUR - tick_diff ;
                        rtc_ext_1=1;
                        ESP_LOGW(TAG_SWB,"W/u us_tmr_act %d %ld",rem_dur,ticks_bfr);
                        rtc_us_tmr=0;

                    }
                    if(timer_wakeup_source==SLP_WKUP_DBL_INACT)
                    {
                        rem_dur=DEFAULT_SLP_PATTERN_DUR - tick_diff;
                        rtc_trv_slp=0;
                        rtc_ext_1=1;
                        ESP_LOGW(TAG_SWB,"W/u RTC_DBL_or_INACT_INTRPT");
                    }
                    }
                    if (((usr_prms_rec.en_dis_alert_nofi & (1<<CNST_GLW_ENDIS_BIT))>>CNST_GLW_ENDIS_BIT)==1)
                    {
                        if (bottle_led_not != 0)
                            const_glow_on(bottle_led_not & 0xFF,(bottle_led_not >> 8)& 0xFF, (bottle_led_not >> 16)& 0xFF);
                        else
                            const_glow_on(255,255, 0);
                    }


                    //need to check the charger interrupt is triggered or not
                    ESP_LOGW(TAG_SWB,"W/u RTC_ACT_CHRG_BUT_INTR"); 
                    uint8_t pin_status = get_chrge_value();
                    if(pin_status == CHARGE_CONNECTED)
                    {
                        swb_curr_state=NO_BOTTLE_STATE;
                        charger_state = CHARGE_CONNECTED;
                        charge_conn_disconn_led_actions(CHARGE_CONNECTED);
                    } 
                    deep_slp_entered=0;
                    rtc_dp_slp=deep_slp_entered;
                    nvm_parameter_write(NVM_DATA,NVM_DEEP_SLEEP_ENTERED,read_len_from_nvm_idf(NVM_DEEP_SLEEP_ENTERED,NVM_DATA),(uint8_t*)&deep_slp_entered);
                }
                break;
                case ESP_SLEEP_WAKEUP_TIMER : 
                {
                    if(rtc_slp_flg==1)
                    {
                    real_tick = esp_rtc_get_time_us()/1000;
                    real_time = get_time();
                    uint32_t tick_diff = (real_tick - prev_tick)/1000;
                    rem_dur= tick_diff;
                    uint32_t time_diff = real_time - prv_time;
                    ESP_LOGI(TAG_SWB,"tick in s %u ",tick_diff);
                    if(tick_diff == time_diff)
                    {
                        ESP_LOGI(TAG_SWB,"tck and tm r sam");
                    }
                    else if (abs(tick_diff - time_diff)>0)
                    {
                        swb_restart_time_check(tick_diff-time_diff);
                        ESP_LOGI(TAG_SWB,"tck and tm r nt sam");
                    }
                    rtc_slp_flg=0;
                    ESP_LOGI(TAG_SWB,"esp tmr %ld %ld %d %d %d %d",real_time,prv_time,real_tick,prev_tick,tick_diff,time_diff);
                    if(timer_wakeup_source == WAKEUP_BY_PATTERN_SLP_TIME ||timer_wakeup_source ==WAKEUP_BY_USER_CONFIG_SLEEP)
                    {
                        rem_dur=DEFAULT_SLP_PATTERN_DUR ;
                        ticks_bfr=get_time();
                        ESP_LOGW(TAG_SWB,"W/u ptrn_slp_us_slp %d %ld",rem_dur,ticks_bfr);
                        rtc_tmr_wk=1;
                    }
                    if(timer_wakeup_source ==WAKEUP_US_TMR||rtc_us_tmr==1)
                    {
                        rem_dur=DEFAULT_SLP_PATTERN_DUR - tick_diff;
                        ticks_bfr=get_time();
                        ESP_LOGW(TAG_SWB,"W/u usr_tmr_wk_up %d %ld ",rem_dur,ticks_bfr);
                        rtc_us_tmr =0;
                        rtc_tmr_wk=1;
                    }
                    if(timer_wakeup_source==SLP_WKUP_DBL_INACT)
                    {
                        rem_dur =DEFAULT_SLP_PATTERN_DUR- tick_diff - 5;
                        custom_os_timer_create(&fresh_start_tmr_hlr,5000,&dp_slp_for_travel,"dp slp fr trv",0,1,0);
                        rtc_tmr_wk=1;
                        ESP_LOGW(TAG_SWB,"W/u Trv_tmr_wk");
                    }
                    }
                    if(timer_wakeup_source ==WAKEUP_BY_USER_CONFIG_SLEEP)
                    {
                        
                        ESP_LOGW(TAG_SWB,"W/u usr_slp_wk_up");
                    }
                    if(timer_wakeup_source==WAKEUP_BY_PATTERN_SLP_TIME)
                    {

                        ESP_LOGW(TAG_SWB,"W/u Ptrn_slp");
                        rtc_ptrn_slp_wk=0;
                    }
                    ESP_LOGW(TAG_SWB,"W/u by tmr");

                    if (((usr_prms_rec.en_dis_alert_nofi & (1<<CNST_GLW_ENDIS_BIT))>>CNST_GLW_ENDIS_BIT)==1)
                    {
                    if (bottle_led_not != 0)
                        const_glow_on(bottle_led_not & 0xFF,(bottle_led_not >> 8)& 0xFF, (bottle_led_not >> 16)& 0xFF);
                    else
                        const_glow_on(255,255, 0);
                }
                //if(timer_wakeup_source!=WAKEUP_BY_USER_CONFIG_SLEEP)
                if(slp_state == SLP_RCVD && timer_wakeup_source==SLP_RCVD_WAKEUP_BY_USER_CONFIG_SLEEP)
                {
                    rtc_us_slp_wk=0;
                    ESP_LOGW(TAG_SWB,"W/u usr_slp_wk_up_slp_rcvd");
                    schedule_enable_disable();
                }
                else
                {
                    queue_event_send(CTRLR_THREAD,SLP_WKE_UP_TMR_EXPRY,NULL,0,IPC_THREAD_CONTEXT,PLD_NOT_PRESENT,IPC_PLD_FREE_NOT_REQ,controller_queue);
                }
            }
            break;
        case ESP_SLEEP_WAKEUP_TOUCHPAD :
            {
                ESP_LOGW(TAG_SWB,"W/u by tchpd"); 
            }

            break;
        case ESP_SLEEP_WAKEUP_ULP : 
            {
                ESP_LOGW(TAG_SWB,"W/u  by ULP prgrm");
            }
            break;
        default : 
            {
                ESP_LOGW(TAG_SWB,"W/u by dp slp: %d\n",wakeup_reason);
            } 
            break;
    }
//if(slp_state == NO_SLP_PROCESS) // Need to change this*************************
if(slp_state != SLP_ENTERED)
{
    check_pending_remdrs_process();

}
}


void data_rcv_in_sleep_mode_check()
{
    time_t slp_dur_srt_time_check=get_time();
    time_t slp_durr_end_time_check=0;
    //nvm_parameter_write(NVM_DATA,NVM_SLP_STRT_TIME,read_len_from_nvm_idf(NVM_SLP_STRT_TIME),(uint8_t*)&slp_dur_srt_time_check);
    nvm_parameter_read(NVM_DATA,NVM_SLP_END_TIME,read_len_from_nvm_idf(NVM_SLP_END_TIME, NVM_DATA),(uint8_t*)&slp_durr_end_time_check);
    time_t remain_sleep_dur=(slp_durr_end_time_check-slp_dur_srt_time_check);
    if(remain_sleep_dur!=0)
    {
        if(read_time_sync_status())
        {
            time_t curr_time=get_time();
            ESP_LOGW(TAG_SWB,"cr tm %ld rmin slp %ld",curr_time,remain_sleep_dur);
            if(curr_time >  slp_durr_end_time_check)
            {
                ESP_LOGW(TAG_SWB,"cr tm > slp");
            }
            else if(curr_time < slp_durr_end_time_check)
            {
                if(os_timer_update_config(&data_rcv_check_tmr_hndle,DATA_RCV_CHECK,1)== pdPASS)
                {
                    ESP_LOGW(TAG_SWB,"dt_rcv_slp_tmr_strd");
                }
            }
        }
        else
        {
            ESP_LOGW(TAG_SWB,"tm nt sync in slp");
        }
    }
}

int16_t  get_snooze_remainder_dur()
{
    time_t  snooze_rem_strt_time=0;
    time_t  snooze_rem_end_time=0;
    int16_t  remaining_dur=0;
    if(esp_reset_reason()==ESP_RST_BROWNOUT|| esp_reset_reason() == ESP_RST_POWERON)
    {
       nvm_parameter_read(NVM_DATA,SNOOZE_REM_STRT_TIME,read_len_from_nvm_idf(SNOOZE_REM_STRT_TIME, NVM_DATA),(uint8_t*)&snooze_rem_strt_time);
    nvm_parameter_read(NVM_DATA,SNOOZE_REM_END_TIME,read_len_from_nvm_idf(SNOOZE_REM_STRT_TIME, NVM_DATA),(uint8_t*)&snooze_rem_end_time); 
    }
    else
    {
    
    snooze_rem_strt_time =rtc_snz_strt_time;
        snooze_rem_end_time = rtc_snz_end_time;
    }
    ESP_LOGW(TAG_SWB,"snze_strt_tm %ld snze_nd_tm %ld",snooze_rem_strt_time,snooze_rem_end_time);
    if(((usr_prms_rec.en_dis_alert_nofi & (1<<SNOOZE_ENDIS_BIT))>>SNOOZE_ENDIS_BIT)==1)
    {
        if(read_time_sync_status())
        { 
            if(usr_prms_rec.snooze_interval!=0)
            {
                time_t curr_time = get_time();
                if(curr_time > snooze_rem_end_time)
                {
                    ESP_LOGW(TAG_SWB,"nt a vld snz rm tm");
                }
                else
                {
                    remaining_dur = (snooze_rem_end_time-curr_time); //secs
                }
            }
        }
        else
        {
            ESP_LOGW(TAG_SWB,"tm nt sync in snz");
        }
    }
    return remaining_dur;

}


int16_t  get_usg_remainder_dur()
{
    //check if any remainders avaiable
    //calculate the remaing duration on that timers if which one is less than 
    //endtime - currtime check first the current timer is less than the current time
    //If remainder time  is greater than the slep duration then config the slp time as slep dur
    //keep one flag to detect which kind of remainders
    //after wakeup check and process the remaining pending duration
    //if the freshenss remainder espired - stop the usage remainder   
    time_t  usg_rem_start_time=0;
    time_t  usg_rem_end_time=0;
    int16_t  remaining_dur=0;
    if(esp_reset_reason()==ESP_RST_BROWNOUT|| esp_reset_reason() == ESP_RST_POWERON)
    {
    nvm_parameter_read(NVM_DATA,NVM_USG_REM_END_TIME,read_len_from_nvm_idf(NVM_USG_REM_END_TIME, NVM_DATA),(uint8_t*)&usg_rem_end_time);
    nvm_parameter_read(NVM_DATA,NVM_USG_REM_STRT_TIME,read_len_from_nvm_idf(NVM_USG_REM_STRT_TIME, NVM_DATA),(uint8_t*)&usg_rem_start_time);
        
    }
    else
    {
    
    usg_rem_start_time=rtc_usg_remdr_strt_time;
        usg_rem_end_time=rtc_usg_remdr_end_time;
    }
    ESP_LOGW(TAG_SWB,"Nrst tm usg_rm_strt_tm %ld\n usg_rm_nd_tm %ld",usg_rem_start_time,usg_rem_end_time);
    time_t curr_time=get_time();
    if(((usr_prms_rec.en_dis_alert_nofi & (1<<USG_ENDIS_BIT))>>USG_ENDIS_BIT)==1)
    {
        if(read_time_sync_status())
        {
            if(usr_prms_rec.usage_remainder!=0)
            {
                ESP_LOGW(TAG_SWB,"usg rm enbld");
                if(curr_time > usg_rem_end_time)
                {
                    ESP_LOGW(TAG_SWB,"nt a vld usg rm tm"); 
                }
                else if(curr_time < usg_rem_end_time)
                {
                    remaining_dur = usg_rem_end_time-curr_time; //secs
                }
                else
                {
                    ESP_LOGW(TAG_SWB,"Invld  usg tm");
                }
            }
            else
            {
                ESP_LOGW(TAG_SWB,"usg rm nt enbld");
            }
        }
        else
        {
            ESP_LOGW(TAG_SWB,"tm nt sync");
        }
    }

    return remaining_dur;
}




int16_t get_freshness_dur()
{
    time_t  frshns_rem_start_time=0;
    time_t  frshns_rem_end_time=0;
    //time_t  pending_frshns_rem_time=0;
    if(esp_reset_reason()==ESP_RST_BROWNOUT|| esp_reset_reason() == ESP_RST_POWERON)
    {
    nvm_parameter_read(NVM_DATA,NVM_FRSHNS_REM_STRT_TIME,read_len_from_nvm_idf(NVM_FRSHNS_REM_STRT_TIME, NVM_DATA),(uint8_t*)&frshns_rem_start_time);
    nvm_parameter_read(NVM_DATA,NVM_FRSHNS_REM_END_TIME,read_len_from_nvm_idf(NVM_FRSHNS_REM_END_TIME, NVM_DATA),(uint8_t*)&frshns_rem_end_time);
    }
    else
    {
    
    frshns_rem_start_time=rtc_frsh_strt_time;
    frshns_rem_end_time =rtc_frsh_end_time;
    }
    int16_t val=0;
    time_t curr_time = get_time();
    if(((usr_prms_rec.en_dis_alert_nofi & (1<<FRESHNESS_ENDIS_BIT))>>FRESHNESS_ENDIS_BIT)==1)
    {
        if(read_time_sync_status())
        {
            if(usr_prms_rec.freshness_tmr_rem!=0)
            {
                ESP_LOGW(TAG_SWB,"frsh rm enbld");
                if(curr_time > frshns_rem_end_time)
                {
                    ESP_LOGW(TAG_SWB," nt a vld frsh rm tm");
                }
                else if(curr_time < frshns_rem_end_time)
                {
                    time_t pending_frshns_rem_time = ((frshns_rem_end_time-curr_time)); //secs
                    val=pending_frshns_rem_time;
                }
            }
            else
            {
                ESP_LOGW(TAG_SWB,"frsh rm nt enbld");
            }
        }
        else
        {
            ESP_LOGW(TAG_SWB," tm nt syncd");
        }
    }

    return val;
}



void check_conumptn_start_time(void)
{ 
    if(esp_reset_reason()==ESP_RST_BROWNOUT|| esp_reset_reason() == ESP_RST_POWERON)
    {
     nvm_parameter_read(NVM_DATA,NVM_USER_CONSUMPTION_STRT_TIME,read_len_from_nvm_idf(NVM_USER_CONSUMPTION_STRT_TIME,NVM_DATA),(uint8_t*)&user_consumption_time);
    
    }
    else
    {
   
    user_consumption_time = rtc_us_cnsmptn_time;
    }
    if(user_consumption_time<DEVICE_MUNF_TIME && user_consumption_time!=0)
    {
        ESP_LOGW(TAG_SWB,"invld_cnsmptn_strt_tm %ld",user_consumption_time);
        user_consumption_time = get_time()-(reboot_sys_time-user_consumption_time);
        ESP_LOGW(TAG_SWB,"vld_cnsmptn_strt_tm %ld",user_consumption_time);
        nvm_parameter_write(NVM_DATA,NVM_USER_CONSUMPTION_STRT_TIME,read_len_from_nvm_idf(NVM_USER_CONSUMPTION_STRT_TIME,NVM_DATA),(uint8_t*)&user_consumption_time);
    }
}


void put_dev_into_sleep_mode(void)
{
    //portDISABLE_INTERRUPTS();
    //esp_sleep_enable_ext0_wakeup(CHARGER_PIN,0);
    esp_sleep_enable_ext1_wakeup(1ULL<<BUTTON_PIN,0);
    //hibernation_initiate
     hibernate();
    get_wakeup_source(FRESH_START);

}

void charge_processing()
{
    uint8_t pin_status = get_chrge_value();
    ESP_LOGW(TAG_SWB,"pn sts %d",pin_status);
    if (pin_status == CHARGE_DISCONNECTED)
    {
        uint8_t data;
        nvm_parameter_read(NVM_DATA,NVM_PROD_TEST,read_len_from_nvm_idf(NVM_PROD_TEST, NVM_DATA),(uint8_t*)&data);
        if(data == 2)
        {
            pr_ready(CHARGER_CHECK_CON);
            return;
        }
        if(swb_curr_state==IDLE_STATE)
        {
#if 0
            uint32_t water_consum_pr_sn = load_cell_get_value(VALUE);
            water_consum_pr_sn = (water_consum_pr_sn * CF_FACTOR);
            pre_volume = water_consum_pr_sn;
#endif

            uint8_t recal_sts;
            nvm_parameter_read(NVM_DATA,NVM_RECAL_SCS_FLG,read_len_from_nvm_idf(NVM_RECAL_SCS_FLG,NVM_DATA),(uint8_t*)&recal_sts);
            if(recal_sts)
            {
                ldcl_func[ldcl_cur_ste](DATA_READ_REQ);
                //ESP_LOGW(TAG_SWB,"volume  %d  prevolume %d ",water_consum_pr_sn,pre_volume);
                nvm_parameter_write(NVM_DATA,NVM_SWB_PRE_VOLUME,read_len_from_nvm_idf(NVM_SWB_PRE_VOLUME,NVM_DATA),(uint8_t*)&pre_volume);
                //queue_event_send(CTRLR_THREAD,FIRST_TIME_MEASURE,NULL,0,IPC_THREAD_CONTEXT,PLD_NOT_PRESENT,IPC_PLD_FREE_NOT_REQ,controller_queue);
            }
            if(swb_curr_state==IDLE_STATE)
            {
                if(comucatn_fsm_state == CONECTIVITY_ON_STATE)
                {
                    os_timer_stop(&connectivity_on_state_tmr,0);
                    comucatn_fsm_state = IDLE_EVENTS_PROCESING_STATE;
                }
            }
        }
        charger_state = CHARGE_DISCONNECTED;
        charge_conn_disconn_led_actions(CHARGE_DISCONNECTED);
        pending_user_config_sleep_process();
        //check the sleep cycle and if there is any calculate the remaining sleep and enter the remaining sleep
        /*uint8_t slp_state=0;
        nvm_parameter_read(NVM_DATA,USER_CONFIG_SLP_STATE,read_len_from_nvm_idf(USER_CONFIG_SLP_STATE,NVM_DATA),(uint8_t*)&slp_state);
        if(slp_state != NO_SLP_PROCESS)
        {
            ESP_LOGW(TAG_SWB,"pin sts in charge_processss***************");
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
              //here need to check this
            }
        }*/

    }
    else if (pin_status == CHARGE_CONNECTED)
    {
        uint8_t data;
        nvm_parameter_read(NVM_DATA,NVM_PROD_TEST,read_len_from_nvm_idf(NVM_PROD_TEST, NVM_DATA),(uint8_t*)&data);
        if(data == 2)
        {
            pr_ready(CHARGER_CHECK_DISCON);
            return;
        }

        swb_curr_state=NO_BOTTLE_STATE;
        charger_state = CHARGE_CONNECTED;
        charge_conn_disconn_led_actions(CHARGE_CONNECTED);
    }
    else
    {

    }

}

void convert_hour_min_to_epoch(uint16_t day_time,uint16_t on_dur,uint8_t next_sch_enable)
{
    uint16_t time_zone=0;
    nvm_parameter_read(NVM_DATA,NVM_TIME_ZONE,read_len_from_nvm_idf(NVM_TIME_ZONE, NVM_DATA),(uint8_t*)&time_zone);
    if((day_time & (1<<11)))
    {
        if(read_time_sync_status())
        {
        time_t epoch_tim_st= get_local_time();
        struct tm *curr_time =localtime(&epoch_tim_st);
        struct tm sch_epoch = *curr_time;
        uint8_t hours = ((day_time)&0X1F);
        uint8_t min = ((day_time >> 5)&0X3F);
        sch_epoch.tm_year = curr_time->tm_year;
        sch_epoch.tm_mon = curr_time->tm_mon;
        sch_epoch.tm_hour = ((day_time)&0X1F);
        sch_epoch.tm_min = 0;
        sch_epoch.tm_sec =(((day_time >> 5)&0X3F)*(MIN_TO_SEC));//need to change
        sch_epoch.tm_isdst = -1;
        if(next_sch_enable)
        {
            printf("next schedule strt time calculated ");
            sch_epoch.tm_mday +=1;
            slp_state=SLP_RCVD;
            rtc_us_cnfg_slp_state=slp_state;
            nvm_parameter_write(NVM_DATA,USER_CONFIG_SLP_STATE,read_len_from_nvm_idf(USER_CONFIG_SLP_STATE,NVM_DATA),(uint8_t*)&slp_state);         
            slp_sch_strt_time=(mktime(&sch_epoch)); //returns GMT
            //SLOW_RAM need to change
                //Once low battery deducted get this from the RTC RAM and commit it in NVM storage
            //nvm_commit(NVM_DATA);
        }
        else
        {
            sch_epoch.tm_mday = curr_time->tm_mday;
            slp_sch_strt_time=(mktime(&sch_epoch)-time_zone);//returns local time hence subtract with time zone 
        }
        slp_sch_end_time = slp_sch_strt_time + (on_dur*MIN_TO_SEC);
        ESP_LOGW(TAG_SWB,"hrs:%d slp_sch_strt_tm %d slp_sch_end_tm %d min: %d\n",hours,slp_sch_strt_time,slp_sch_end_time,min);
        rtc_us_cnfg_slp_strt_time=slp_sch_strt_time;
        rtc_us_cnfg_slp_end_time= slp_sch_end_time;
        nvm_parameter_write(NVM_DATA,NVM_USER_CONFIG_SLP_STRT_TIME,read_len_from_nvm_idf(NVM_USER_CONFIG_SLP_STRT_TIME,NVM_DATA),(uint8_t*)&slp_sch_strt_time);
        nvm_parameter_write(NVM_DATA,NVM_USER_CONFIG_SLP_END_TIME,read_len_from_nvm_idf(NVM_USER_CONFIG_SLP_END_TIME,NVM_DATA),(uint8_t*)&slp_sch_end_time);
        }
    }
    else
   {
        
        slp_sch_strt_time=0XFF;
        slp_sch_end_time=0XFF;
        if(slp_state == SLP_RCVD)
        {
            slp_state=NO_SLP_PROCESS;
            rtc_us_cnfg_slp_state=slp_state;
            nvm_parameter_write(NVM_DATA,USER_CONFIG_SLP_STATE,read_len_from_nvm_idf(USER_CONFIG_SLP_STATE,NVM_DATA),(uint8_t*)&slp_state);
            //SLOW_RAM need to change
                //Once low battery deducted get this from the RTC RAM and commit it in NVM storage
           // nvm_commit(NVM_DATA);
        }
        else
        {
             ESP_LOGI(TAG_SWB,"slp ste in els %d",slp_state);
        }
        rtc_us_cnfg_slp_strt_time=slp_sch_strt_time;
        rtc_us_cnfg_slp_end_time= slp_sch_strt_time;
        nvm_parameter_write(NVM_DATA,NVM_USER_CONFIG_SLP_STRT_TIME,read_len_from_nvm_idf(NVM_USER_CONFIG_SLP_STRT_TIME,NVM_DATA),(uint8_t*)&slp_sch_strt_time);
        nvm_parameter_write(NVM_DATA,NVM_USER_CONFIG_SLP_END_TIME,read_len_from_nvm_idf(NVM_USER_CONFIG_SLP_END_TIME,NVM_DATA),(uint8_t*)&slp_sch_end_time);
    }
    //nvm_commit(NVM_DATA);
}

void schedule_enable_disable()
{
    uint16_t inactive_time=0;
    uint16_t inactive_dur=0;
    nvm_parameter_read(NVM_DATA,NVM_SLEEP_INACTIVE,read_len_from_nvm_idf(NVM_SLEEP_INACTIVE, NVM_DATA),(uint8_t*)&inactive_time);
    nvm_parameter_read(NVM_DATA,NVM_SLEEP_DURATION,read_len_from_nvm_idf(NVM_SLEEP_DURATION, NVM_DATA),(uint8_t*)&inactive_dur);

    controller_event_info alarm_event;
    alarm_event.pld.pld_ptr = custom_os_malloc(20);
    alarm_event.length = 4;
    //memcpy(alarm_event.pld.pld_ptr,usr_prms_events->pld.pld_ptr,4);
    s_alarm_sch_cfg *alarm_sch_cfg_tmp;
    alarm_sch_cfg_tmp = (alarm_event.pld.pld_ptr)+4;
    alarm_sch_cfg_tmp->day_time = ((inactive_time)&0x7FF)|(0<<11); //sch disable
    alarm_sch_cfg_tmp->app_idx=0;
    alarm_sch_cfg_tmp->day_flag=0XFF;
    alarm_sch_cfg_tmp->app_id=1;
    alarm_sch_cfg_tmp->rly_id=0;
    alarm_sch_cfg_tmp->epoch_tm=0;
    alarm_sch_cfg_tmp->on_dur = inactive_dur;
    uint8_t upt_cnt_1 =alrm_sch_receive(&alarm_event);
    if(upt_cnt_1)
    {
         ESP_LOGW(TAG_SWB,"sch_disbld_in_slp");
        alrm_sch_copy_and_sort();
        alrm_sch_mngr_start_least_timer();
    }

    uint16_t inactive_time_1=0;
    uint16_t inactive_dur_1=0;
    nvm_parameter_read(NVM_DATA,NVM_SLEEP_INACTIVE,read_len_from_nvm_idf(NVM_SLEEP_INACTIVE, NVM_DATA),(uint8_t*)&inactive_time_1);
    nvm_parameter_read(NVM_DATA,NVM_SLEEP_DURATION,read_len_from_nvm_idf(NVM_SLEEP_DURATION, NVM_DATA),(uint8_t*)&inactive_dur_1);

    controller_event_info alarm_event_1;
    alarm_event_1.pld.pld_ptr = custom_os_malloc(20);
    alarm_event_1.length = 4;
    //memcpy(alarm_event.pld.pld_ptr,usr_prms_events->pld.pld_ptr,4);
    s_alarm_sch_cfg *alarm_sch_cfg_tmp_1;
    alarm_sch_cfg_tmp_1 = (alarm_event_1.pld.pld_ptr)+4;
    alarm_sch_cfg_tmp_1->day_time = ((inactive_time_1)&0x7FF)|(1<<11); //enable
    alarm_sch_cfg_tmp_1->app_idx=0;
    alarm_sch_cfg_tmp_1->day_flag=0XFF;
    alarm_sch_cfg_tmp_1->app_id=1;
    alarm_sch_cfg_tmp_1->rly_id=0;
    alarm_sch_cfg_tmp_1->epoch_tm=0;
    alarm_sch_cfg_tmp_1->on_dur = inactive_dur_1;
    uint8_t upt_cnt =alrm_sch_receive(&alarm_event_1);
    if(upt_cnt)
    {
        ESP_LOGW(TAG_SWB,"sch_enbld_in_slp");
        alrm_sch_copy_and_sort();
        alrm_sch_mngr_start_least_timer();
    }
}


void sleep_state_process()
{
    //if FSM state is in idle  state && communication FSM is in connectivity off state
    //change the state to connectivity on state and start the 10 secs timer
    uint8_t slp_state=0;
    uint8_t fresh_flash=0;
    uint8_t dev_in_slp_mode=0;
    time_t user_config_slp_pending_dur=0;
    nvm_parameter_read(NVM_DATA,NVM_DEV_IN_SLEEP,read_len_from_nvm_idf(NVM_DEV_IN_SLEEP, NVM_DATA),(uint8_t*)&dev_in_slp_mode);
    nvm_parameter_read(NVM_DATA,NVM_FIRST_FLASH,read_len_from_nvm_idf(NVM_FIRST_FLASH,NVM_DATA),(uint8_t*)&fresh_flash);
    if(esp_reset_reason()==ESP_RST_BROWNOUT|| esp_reset_reason() == ESP_RST_POWERON)
    {
    nvm_parameter_read(NVM_DATA,USER_CONFIG_SLP_STATE,read_len_from_nvm_idf(USER_CONFIG_SLP_STATE,NVM_DATA),(uint8_t*)&slp_state);
        
    }
    else
    {
    
    slp_state= rtc_us_cnfg_slp_state;
    }
    printf("slp ste  %d   slp_sch_strt_tm  %d slp_sch_nd_tm %d\n ",slp_state,slp_sch_strt_time,slp_sch_end_time);
    printf("swb_cr_ste %d\n comuctn_fsm_ste %d  frsh_flsh %d\n", swb_curr_state,comucatn_fsm_state,fresh_flash);
     if(fresh_flash!=0)
    {
        if(slp_state == NO_SLP_PROCESS)
        {
            if(swb_curr_state==IDLE_STATE && comucatn_fsm_state == CONECTIVITY_OFF_STATE && pairing_mode_enable==0)
            {
                comucatn_fsm_state=CONECTIVITY_ON_STATE;
                os_timer_update_config(&connectivity_on_state_tmr,CONNECTIVITY_ON_STATE_TIME,1);
            }
            else if(swb_curr_state==IDLE_STATE && comucatn_fsm_state == IDLE_EVENTS_PROCESING_STATE)
            {
                comucatn_fsm_state=CONECTIVITY_OFF_STATE;
            }
        }
        else if(slp_state == SLP_RCVD)
        {
            if(swb_curr_state==IDLE_STATE && comucatn_fsm_state ==  CONECTIVITY_OFF_STATE && pairing_mode_enable==0 && slp_sch_strt_time!=0XFF && slp_sch_strt_time!=0 && slp_rcv_actn_done==0)
            {
                if(read_time_sync_status())
                {
                    time_t curr_time=get_time();
                    if(curr_time > slp_sch_strt_time)
                    {
                        printf("neeed to check and clear this errorrrrrr");
                        if (curr_time < slp_sch_end_time)
                        {
                            user_config_slp_pending_dur = slp_sch_end_time -curr_time;
                               printf("us remin dur %ld",user_config_slp_pending_dur);

                               slp_state =SLP_ENTERED;
                               rtc_us_cnfg_slp_state=slp_state;
                               nvm_parameter_write(NVM_DATA,USER_CONFIG_SLP_STATE,read_len_from_nvm_idf(USER_CONFIG_SLP_STATE,NVM_DATA),(uint8_t*)&slp_state);
                               os_timer_update_config(&sleep_state_handle,SHUTDOWN_TIME,0);
                               //slp_state=NO_SLP_PROCESS;
                        //slp_state=SLP_RCVD
                        //nvm_parameter_write(NVM_DATA,USER_CONFIG_SLP_STATE,read_len_from_nvm_idf(USER_CONFIG_SLP_STATE,NVM_DATA),(uint8_t*)&slp_state);
                        //nvm_commit(NVM_DATA);
                        //no process this anyway this can't run sleep state will moved tio
                        } 
                    }
                    else if(curr_time == slp_sch_strt_time)
                    {
                        printf("slp_strt_tm_eql_in_slp_rcv"); 
                        //no need if equal the req timer will trigger from scedule
                    }
                    else if (curr_time < slp_sch_strt_time)
                    {
                        user_config_slp_pending_dur = slp_sch_strt_time-curr_time;
                        if(user_config_slp_pending_dur<= 300)
                        {
                            printf("usr cnfg slp tm was les thn 5 min ");
                        }
                        else
                        {
                            printf("con tmr str");
                            slp_rcv_actn_done=1;
                            os_timer_update_config(&connectivity_on_state_tmr,CONNECTIVITY_ON_STATE_TIME,1);
                            // until the sleep strt time hits need to run the
                        }
                    }
                }
            }
            else if(swb_curr_state==IDLE_STATE && comucatn_fsm_state == IDLE_EVENTS_PROCESING_STATE)
            {
                comucatn_fsm_state=CONECTIVITY_OFF_STATE;

            }
        }
        else if(slp_state == SLP_ENTERED)
        {
            if(swb_curr_state==IDLE_STATE && pairing_mode_enable==0 && slp_sch_strt_time!=0XFF && slp_sch_strt_time!=0 && shut_down_entered==0)//comunication FSM need to check 
            {
                if(read_time_sync_status())
                {
                    time_t curr_time = get_time();
                    if(curr_time > slp_sch_end_time)
                    {
                        //slp_state=NO_SLP_PROCESS;
                        // check if still schedule enabled 
                        slp_state=SLP_RCVD;
                        rtc_us_cnfg_slp_state=slp_state;
                        nvm_parameter_write(NVM_DATA,USER_CONFIG_SLP_STATE,read_len_from_nvm_idf(USER_CONFIG_SLP_STATE,NVM_DATA),(uint8_t*)&slp_state);
                        //nvm_commit(NVM_DATA);
                        ///SLOW_RAM need to change
                        //Once low battery deducted get this from the RTC RAM and commit it in NVM storage
                        convert_hour_min_to_epoch(usr_prms_rec.inactive_time,usr_prms_rec.inactive_dur,1);
                        //here we need to start the next schedule process
                        //no process
                    }
                    else if(curr_time == slp_sch_end_time)
                    {
                         printf(" crnt tm nd slp end  tm is eql\n");
                        //no need if equal the req timer will trigger from scedule until this handles in light sleep mode
                    }
                    else if (curr_time < slp_sch_end_time)
                    {
                        //if(curr_day == slp_sch_end_day)
                        {
                        user_config_slp_pending_dur = slp_sch_end_time-curr_time;
                        os_timer_update_config(&sleep_state_handle,SHUTDOWN_TIME,0);
                        shut_down_entered=1;
                    }
                       /* else
                        {

                        }*/
                    }
                }
            }
            else if(swb_curr_state==IDLE_STATE && comucatn_fsm_state == IDLE_EVENTS_PROCESING_STATE)
            {
                comucatn_fsm_state=CONECTIVITY_OFF_STATE;
            }
        }
    }
    else
    {
        fresh_flash=1;
        nvm_parameter_write(NVM_DATA,NVM_FIRST_FLASH,read_len_from_nvm_idf(NVM_FIRST_FLASH,NVM_DATA),(uint8_t*)&fresh_flash);
        nvm_commit(NVM_DATA);
        if(swb_curr_state==CONTAINER_PWR_OFF_STATE)
        {
            put_dev_into_sleep_mode(); //initial deep sleep mode
        }
    }
}
void pr_ready(uint8_t data)
{
    switch(data)
    {
        case DIMMER_CHECK:
            {
                pattern(255,0,0,CIRCULAR_PATTERN,2,300,0);
                pattern(0,255,0,CIRCULAR_PATTERN,2,300,0);
                pattern(0,0,255,CIRCULAR_PATTERN,2,300,0);
            }
            break;
        case ADXL_CHECK:
            {
                pattern(0,0,255,BREATHE_PATTERN,2,25,0);
                break;
            }
        case ADXL_INACT_CHECK:
            {
                pattern(255,0,0,BREATHE_PATTERN,2,25,0);
                break;
            }
        case CHARGER_CHECK_CON:
            {
                pattern(255,0,0,BREATHE_PATTERN,2,25,0);
                //pass message should be sent
                break;
            }
        case CHARGER_CHECK_DISCON:
            {
                pattern(0,255,0,BREATHE_PATTERN,2,25,0);
                //pass message should be sent
                //
            }
                break;
        case LOADCELL_CHECK_1:
            {
                prod_rdy_lc_1  = (uint32_t)load_cell_get_value(VALUE);
                ESP_LOGW(TAG_SWB,"loadcell value %d",prod_rdy_lc_1);
                pattern(255,255,0,BREATHE_PATTERN,2,25,0);
                break;
            }
        case LOADCELL_CHECK_2:
            {
                uint32_t temp_lc_val= (uint32_t)load_cell_get_value(VALUE);
                ESP_LOGW(TAG_SWB,"ldcl val %d",prod_rdy_lc_1);
                if((temp_lc_val-prod_rdy_lc_1)>100000)
                {
                    prod_rdy_lc_1=temp_lc_val;
                    pattern(255,255,0,BREATHE_PATTERN,2,25,0);
                    //pass message should be sent
                }
                else
                {
                    pattern(255,0,0,BREATHE_PATTERN,2,25,0);
                    //fail_message
                }
                break;
            }

        case LOADCELL_CHECK_3:
            {
                uint32_t temp_lc_val= (uint32_t)load_cell_get_value(VALUE);
                ESP_LOGW(TAG_SWB,"ldcl val %d",temp_lc_val);
                if((temp_lc_val-prod_rdy_lc_1)>100000)
                {
                    prod_rdy_lc_1=temp_lc_val;
                    pattern(255,255,0,BREATHE_PATTERN,2,25,0);
                    //pass message should be sent
                }
                else
                {
                    //fail_message
                    pattern(255,0,0,BREATHE_PATTERN,2,25,0);
                }
               break;
          }
        default:
            ESP_LOGW(TAG_SWB,"dflt cse in prdctn rdy sftwr");
        }
}
void deep_sleep_timer_callback(void *arg) {
    //
    dimmer_RGB_off();
    hibernate();

    //esp_deep_sleep_start();  // Safe to call here
}
void check_conn_nd_sleep()
{
    if(get_curr_conn_cnt() == 0)
    {
                 ESP_LOGW(TAG_SWB,"invld_pos");
                 uint32_t  rem_notify =0;
                  rem_notify = 1 << 5;
                  rtc_swb_ntfy= rem_notify;
                 nvm_parameter_write(NVM_DATA,SWB_NOTIFY_STS,read_len_from_nvm_idf(SWB_NOTIFY_STS, NVM_DATA),(uint8_t*)&rem_notify);
                 //nvm_commit(NVM_DATA);
                  Con_notify_sts((uint8_t*)&rem_notify,CON_NOTIFY_STS,sizeof(rem_notify),0,NOTIFY,0);
                  if (((usr_prms_rec.en_dis_alert_nofi & (1<<CNST_GLW_ENDIS_BIT))>>CNST_GLW_ENDIS_BIT)==1)
                       {
                        const_glow_off();
                        }
                  if (error_detect_led_not !=0)
                   pattern((error_detect_led_not & 0xFF) ,((error_detect_led_not>>8)&0xFF),((error_detect_led_not>>16)&0xFF),((error_detect_led_not>>32)&0x03),((error_detect_led_not>>40)&0xFF),((error_detect_led_not>>24)&0xFF),0);
                else 
                    pattern(255,0,0,BREATHE_PATTERN,2,25,0);
                 uint8_t cnt=0;
                 nvm_parameter_write(NVM_DATA,ADXL_ERR_CNT,read_len_from_nvm_idf(ADXL_ERR_CNT,NVM_DATA),(uint8_t*)&cnt);
                 nvm_commit(NVM_DATA);
                 custom_os_timer_create(&trv_tmr_hndl,4000,&dp_slp_for_travel,"dp slp fr trv",0,1,0);
    }
    else
    {
        //connectivity 
        //invalid position bottle notification
               ESP_LOGW(TAG_SWB,"invld_pos");
                 uint32_t  rem_notify =0;
                  rem_notify = 1 << 5;
                  rtc_swb_ntfy= rem_notify;
                 nvm_parameter_write(NVM_DATA,SWB_NOTIFY_STS,read_len_from_nvm_idf(SWB_NOTIFY_STS, NVM_DATA),(uint8_t*)&rem_notify);
                 //nvm_commit(NVM_DATA);
                  Con_notify_sts((uint8_t*)&rem_notify,CON_NOTIFY_STS,sizeof(rem_notify),0,NOTIFY,0);
                  if (((usr_prms_rec.en_dis_alert_nofi & (1<<CNST_GLW_ENDIS_BIT))>>CNST_GLW_ENDIS_BIT)==1)
                       {
                        const_glow_off();
                        }
                  if (error_detect_led_not !=0)
                   pattern((error_detect_led_not & 0xFF) ,((error_detect_led_not>>8)&0xFF),((error_detect_led_not>>16)&0xFF),((error_detect_led_not>>32)&0x03),((error_detect_led_not>>40)&0xFF),((error_detect_led_not>>24)&0xFF),0);
                else 
                    pattern(255,0,0,BREATHE_PATTERN,3,25,0);
                 uint8_t cnt=0;
                 nvm_parameter_write(NVM_DATA,ADXL_ERR_CNT,read_len_from_nvm_idf(ADXL_ERR_CNT,NVM_DATA),(uint8_t*)&cnt);
                 nvm_commit(NVM_DATA);
               queue_event_send(CTRLR_THREAD, INACT_INTR, NULL, 0,IPC_ISR_CONTEXT, PLD_NOT_PRESENT, IPC_PLD_FREE_NOT_REQ, controller_queue);
    }
}
void travelling_mode( controller_event_info* dbl_tap_event)
{
    switch(dbl_tap_event->event)
    {
        case UNSTABLE:
            {
             ESP_LOGW(TAG_SWB,"unstable");            
            check_conn_nd_sleep();
            }
            break;
        default :
                ESP_LOGW(TAG_SWB," NT VLD TMD %d",dbl_tap_event->event);
                break;
    }
}



#endif
