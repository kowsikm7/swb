#ifdef SVR_OTA_ENB
#pragma GCC push_options
#pragma GCC optimize ("O0")
#endif
#include "custom_os_timer.h"
#include <string.h>
#include <unistd.h>
#include <sys/param.h>
#include "platform_headers.h"
#include "platform_api_common.h"
#include "lwip/err.h"
#include "lwip/sockets.h"
#include "custom_os_thread.h"
#include "custom_os_queue.h"
#include "relay_common.h"
#include "energy_ic_drv_common.h"
#include "temp_drv_common.h"
#include "energy_ic_drv_common.h"
#include "flow_sens_drv_common.h"
#include "msg_enc_dec.h"
#include "swh_usg_state_hdlr.h"
#include "skt_ste_hdlr.h"
#include "sntp_sync_time.h"
#include "msg_grup_stru.h"
#include "msg_ste_hdlr.h"
#include "alrm_sch_cfg.h"
#include "iinv_log.h"
#include "custom_os_memory.h"
#include "skt_button_common.h"
#include "skt_led_common.h"
#include "event_list.h"
#include "os_config.h"
#include "mbedtls_multi_server.h"
#include "custom_os_memory.h"
#include "dynamic_cert.h"
#include "pair_conn.h"
#include "ble_conn_estab.h"

#ifndef SWB_MODE
#include "offline_handling.h"
#else
#include "swb_offline_handling.h"
#include "swb_ste_hdlr.h"
#endif
#include "nvm_common.h"
#include "msg_ste_hdlr.h"
#ifdef SPNL_MODE
#include "smt_pnl_gpio_drv.h"
#endif
#include "custom_sem_os.h"
#include "smoke_drv_common.h"
#ifdef WIFI_ENB
#include "Https_ota.h"
#endif
#ifdef vidyuraksha
#include "i2c_drv_common.h"
#endif
//#define REVISON_NUMBER REV_NUM - uncommand before checkin
#define REVISON_NUMBER 12000




//#include "mosfet.h"
//#include "heap_eram.h"
//#define REVISON_NUMBER REV_NUM

uint16_t svn_rev_num=0;
// Define the UART port number and the GPIO pins to be used for RX and TX.
//#define UART_NUM UART_NUM_0   // You can choose UART_NUM_0, UART_NUM_1, or UART_NUM_2
#define TX_PIN 25             // Replace with the GPIO pin you want to use for TX
#define RX_PIN 15             // Replace with the GPIO pin you want to use for RX
#define Flw_range 64
#define TIME_LUT_BYTE_SIZE 23
#define UP_TIME 60000
#define ESP_RST_SW 3
#define ESP_RST_INT_WDT 5
#define ESP_RST_TASK_WDT 6
#define ESP_RST_WDT 7
#define ESP_RST_BROWNOUT 9
#define ESP_RST_PANIC 4
#define STM660_PSHOLD_PIN 4
uint8_t wdt_rst_check_flag = 0;
extern uint8_t serial_num[17];
void* xrly_Handler;
#include "mbedtls/platform.h"
#if defined(MBEDTLS_MEMORY_BUFFER_ALLOC_C)
#include "mbedtls/memory_buffer_alloc.h"
#endif
#if defined(MBEDTLS_MEMORY_BUFFER_ALLOC_C)
//unsigned char alloc_buf[MBEDTLS_STATIC_BUFF_SIZE];
#endif

//For vidhyuraksha 2.0
#ifdef vidyuraksha
#include "gpio_exp_drv_hdr.h"
#include "vR_2_0_E_IC_hdr.h"
#endif
//void smoke_set_cb();
//end for VR 2.0
//end for VR 2static const char* TAG = "APP_MN";
static const char* TAG = "APP_MN";

//extern void* b_connectivity_periodic_timer_handler;
void* uptime_dur;
void* log_sem;
void* end_idx_sem;
void*rtc_rty_tmr;
void read_flash_data(void);
void read_user_config_flash_data(void);
void ble_conn_check_tmr_start(void);
extern void Read_connectivity_flash_data(void);
double AmpsRMS;
uint8_t device_power_on;
uint8_t hardware_version=0;
void* xlog_Handler;
void* xctrl_Handler;
void* xmessage_Handler;
extern int MBEDTLS_SSL_OUT_CONTENT_LEN,MBEDTLS_SSL_IN_CONTENT_LEN;// out - 1600, in - 2500
void* xswb_ui_Handler;
void* xrx_Handler;
void* xtx_Handler;
extern volatile uint32_t  nvm_commit_cnt;
StaticTask_t xTaskBuffer_ctrl_thread;
StaticTask_t xTaskBuffer_logr_thread;
StaticTask_t xTaskBuffer_msgs_thread;
StaticTask_t xTaskBuffer_rxpr_thread;
StaticTask_t xTaskBuffer_txpr_thread;

StackType_t  xStack_ctrl_thread[CTRL_STATE_STACK_SIZE];
StackType_t  xStack_logr_thread[DEVICE_LOGG_STACK_SIZE];
StackType_t  xStack_msgs_thread[MSG_STATE_STACK_SIZE ];
StackType_t  xStack_rxpr_thread[RX_PRIORITY_STACK_SIZE ];
StackType_t  xStack_txpr_thread[TX_STACK_SIZE ];

uint8_t rem_ota_mins = 0;// srv_OTA_Time(minutes)
extern uint8_t dc_reset_flag;
uint32_t pre_temp = 0;
uint32_t chksum_chk=0;
time_lut nvm_tim_lut_val;  //VID

PERIODIC_NOTIFY_GYSR periodic_notify_gyser;	//VID
PERIODIC_NOTIFY_TEMP periodic_notify_temp;	//VID
//commun_interface_t intf;	//VID

/*void smoke_set_cb()
   {
   uint8_t input_data;
   esp_err_t ret;
    ret = tca6408a_read_register(TCA6408A_INPUT_PORT, &input_data);
    void new_uart_init()
    {
    new_echo_task();
    }
    ret = tca6408a_write_register(TCA6408A_OUTPUT_PORT, (input_data | 0x03));
    if (ret == ESP_OK) {
   ESP_LOGI(TAG, "Smoke set Successfully");
    }
   else {
 ESP_LOGE(TAG, "Smoke set error");
    }
    }



void new_uart_init()
{
    new_echo_task();
}
*/
void rtc_try_cb()
{
    uint8_t ret = rtc_esp_time_sync();;
    if(ret == 1)
    {
        os_timer_update_config(&rtc_rty_tmr,5000,0);
    }
    else
    {
        set_alarm_mngr_state(TIME_SYNCED);
    }

}
void hardware_setup()
{
    uint8_t r_led=0;
    uint8_t g_led=0;
    uint8_t b_led=0;
    uint8_t relay_gpio=0;
    uint8_t cf_gpio=0;
    uint8_t cf1_gpio=0;
    uint8_t sel_gpio=0;
    uint8_t flow_gpio=0;
    uint8_t temp_gpio=0;
    uint8_t  butt_gpio=0;
    uint8_t button_glitch=0;
    uint16_t flow_litre_count=0;
    uint16_t curr_ref_param=0;
    uint32_t vol_ref_param=0;
    uint32_t pow_ref_param=0;
    uint8_t hardware_type=0;
    uint8_t software_version=0;
    uint8_t enrgy_cali_mode=0;
    uint8_t base_pin=0;
    uint8_t ld_scl;
    uint8_t ld_sda;

    s_sm_skt_relay_cb relay_cb;
    #ifndef SWB_MODE 
    nvm_parameter_read(NVM_DATA,NVM_HW_TYPE,read_len_from_nvm_idf(NVM_HW_TYPE,NVM_DATA),(uint8_t*)&hardware_type);
    #elif SWB_MODE  
    nvm_parameter_read(RD_ONLY_DATA,NVM_HW_TYPE,read_len_from_nvm_idf(NVM_HW_TYPE, RD_ONLY_DATA),(uint8_t*)&hardware_type);
    #endif
    nvm_parameter_read(RD_ONLY_DATA,NVM_HW_VER,read_len_from_nvm_idf(NVM_HW_VER,RD_ONLY_DATA),(uint8_t*)&hardware_version);
    nvm_parameter_read(RD_ONLY_DATA,NVM_SW_VER,read_len_from_nvm_idf(NVM_SW_VER,RD_ONLY_DATA),(uint8_t*)&software_version);
    ESP_LOGW(TAG,"HWD_TYP %d HW_VER %d SW_VER %d",hardware_type,hardware_version,software_version);

    nvm_parameter_read(RD_ONLY_DATA,NVM_GPIO_RLY,read_len_from_nvm_idf(NVM_GPIO_RLY,RD_ONLY_DATA),(uint8_t*)&relay_gpio);

    nvm_parameter_read(RD_ONLY_DATA,NVM_GPIO_R_LED,read_len_from_nvm_idf(NVM_GPIO_R_LED,RD_ONLY_DATA),(uint8_t*)&r_led);

    nvm_parameter_read(RD_ONLY_DATA,NVM_GPIO_G_LED,read_len_from_nvm_idf(NVM_GPIO_G_LED,RD_ONLY_DATA),(uint8_t*)&g_led);

    nvm_parameter_read(RD_ONLY_DATA,NVM_GPIO_B_LED,read_len_from_nvm_idf(NVM_GPIO_B_LED,RD_ONLY_DATA),(uint8_t*)&b_led);
    nvm_parameter_read(RD_ONLY_DATA,NVM_RLY_OFF_STATE_TIMER,read_len_from_nvm_idf(NVM_RLY_OFF_STATE_TIMER,RD_ONLY_DATA),(uint8_t*)&relay_cb.relay_off_ste_tmr);
    nvm_parameter_read(RD_ONLY_DATA,NVM_RLY_ON_OFF_MIN_TMR,read_len_from_nvm_idf( NVM_RLY_ON_OFF_MIN_TMR,RD_ONLY_DATA),(uint8_t*)&relay_cb.relay_on_to_off_tmr );
    nvm_parameter_read(RD_ONLY_DATA,NVM_RLY_OFF_ON_MIN_TMR,read_len_from_nvm_idf( NVM_RLY_OFF_ON_MIN_TMR,RD_ONLY_DATA),(uint8_t*)&relay_cb.relay_off_to_on_tmr);
    nvm_parameter_read(RD_ONLY_DATA,NVM_RLY_ON_STATE_TIMER,read_len_from_nvm_idf(NVM_RLY_ON_STATE_TIMER,RD_ONLY_DATA),(uint8_t*)&relay_cb.relay_on_ste_tmr);
    ESP_LOGW(TAG,"rly_gio %d rld %d gld %d bld %d rly_off_ste_tmr %d rly_on_off_time %d rly_off_on_time %d rly_on_ste_tmr%d",relay_gpio,r_led,g_led, b_led,relay_cb.relay_off_ste_tmr,relay_cb.relay_on_to_off_tmr,relay_cb.relay_off_to_on_tmr,relay_cb.relay_on_ste_tmr);

    nvm_parameter_read(RD_ONLY_DATA,NVM_GPIO_BUTTON,read_len_from_nvm_idf(NVM_GPIO_BUTTON,RD_ONLY_DATA),(uint8_t*)&butt_gpio);

    nvm_parameter_read(RD_ONLY_DATA,NVM_BUTTON_GLITCH_TM,read_len_from_nvm_idf(NVM_BUTTON_GLITCH_TM,RD_ONLY_DATA),(uint8_t*)&button_glitch);

    ESP_LOGW(TAG,"btn_gio %d btn_glt %d",butt_gpio,button_glitch);

    //ESP_LOGW(TAG,"btn_gio %d btn_glt %d",butt_gpio,button_glitch);

    nvm_parameter_read(RD_ONLY_DATA,NVM_GPIO_FLOW,read_len_from_nvm_idf(NVM_GPIO_FLOW,RD_ONLY_DATA),(uint8_t*)&flow_gpio);
    nvm_parameter_read(RD_ONLY_DATA, NVM_REFERNCE_FLOW_COUNT_VALUE ,read_len_from_nvm_idf( NVM_REFERNCE_FLOW_COUNT_VALUE,RD_ONLY_DATA),(uint8_t*)&flow_litre_count);
    ESP_LOGI(TAG,"flw_gio %d flw_ltr_cnt %d",flow_gpio,flow_litre_count);

    nvm_parameter_read(RD_ONLY_DATA,NVM_GPIO_TEMP_SENS,read_len_from_nvm_idf(NVM_GPIO_TEMP_SENS,RD_ONLY_DATA),(uint8_t*)&temp_gpio);
    ESP_LOGW(TAG,"temp_gpio %d",temp_gpio);

    nvm_parameter_read(RD_ONLY_DATA,NVM_GPIO_ENG_CF,read_len_from_nvm_idf(NVM_GPIO_ENG_CF,RD_ONLY_DATA),(uint8_t*)&cf_gpio);
    nvm_parameter_read(RD_ONLY_DATA,NVM_GPIO_ENG_CF1,read_len_from_nvm_idf(NVM_GPIO_ENG_CF1,RD_ONLY_DATA),(uint8_t*)&cf1_gpio);
    nvm_parameter_read(RD_ONLY_DATA,NVM_GPIO_ENG_SEL,read_len_from_nvm_idf(NVM_GPIO_ENG_SEL,RD_ONLY_DATA),(uint8_t*)&sel_gpio);
    nvm_parameter_read(RD_ONLY_DATA,NVM_REFERENCE_PARAM_CUR,read_len_from_nvm_idf( NVM_REFERENCE_PARAM_CUR,RD_ONLY_DATA),(uint8_t*)&curr_ref_param);
    #ifndef SWB_MODE 
    uint8_t nvm_vers_num=get_ro_nvm_ver();
    if(nvm_vers_num==1)
    {
        nvm_parameter_read(RD_ONLY_DATA,NVM_REFERENCE_PARAM_VOL,read_len_from_nvm_idf(NVM_REFERENCE_PARAM_VOL,RD_ONLY_DATA),(uint8_t*)&vol_ref_param);
    }
    else if(nvm_vers_num>=2)
    {
        nvm_parameter_read(RD_ONLY_DATA,NVM_REFERENCE_PARAM_VOL_VER_2,read_len_from_nvm_idf(NVM_REFERENCE_PARAM_VOL_VER_2,RD_ONLY_DATA),(uint8_t*)&vol_ref_param);
    }
    nvm_parameter_read(RD_ONLY_DATA,NVM_REFERENCE_PARAM_POWER,read_len_from_nvm_idf(NVM_REFERENCE_PARAM_POWER,RD_ONLY_DATA),(uint8_t*)&pow_ref_param);
    nvm_parameter_read(RD_ONLY_DATA,NVM_ENERGY_IC_CAL,read_len_from_nvm_idf(NVM_ENERGY_IC_CAL,RD_ONLY_DATA),(uint8_t*)&enrgy_cali_mode);
    ESP_LOGW(TAG,"enrgy_cali_mode %d",enrgy_cali_mode);
    //enrgy_cali_mode=1;
    if(enrgy_cali_mode==1)
    {
        printf("Enrg updtd\n");
        calibration_mode_upd(enrgy_cali_mode);
        //os_timer_update_config(&b_connectivity_periodic_timer_handler,3500,0);
    }
    ESP_LOGW(TAG,"cf_gio %d cf1_gio %d sel_gio %d",cf_gpio, cf1_gpio,sel_gpio);
    ESP_LOGW(TAG,"curr %d volt %d pwr %d", curr_ref_param,vol_ref_param,pow_ref_param);
    uint8_t cf_1_gpio;
    uint8_t cf1_1_gpio;
    uint8_t sel_1_gpio;
    uint8_t cf_2_gpio;
    uint8_t cf1_2_gpio;
    uint8_t sel_2_gpio;

    nvm_parameter_read(RD_ONLY_DATA,NVM_GPIO_ENG_CF_1,read_len_from_nvm_idf(NVM_GPIO_ENG_CF_1,RD_ONLY_DATA),(uint8_t*)&cf_1_gpio);
    nvm_parameter_read(RD_ONLY_DATA,NVM_GPIO_ENG_CF1_1,read_len_from_nvm_idf(NVM_GPIO_ENG_CF1_1,RD_ONLY_DATA),(uint8_t*)&cf1_1_gpio);
    nvm_parameter_read(RD_ONLY_DATA,NVM_GPIO_ENG_SEL_1,read_len_from_nvm_idf(NVM_GPIO_ENG_SEL_1,RD_ONLY_DATA),(uint8_t*)&sel_1_gpio);
    nvm_parameter_read(RD_ONLY_DATA,NVM_GPIO_ENG_CF_2,read_len_from_nvm_idf(NVM_GPIO_ENG_CF_2,RD_ONLY_DATA),(uint8_t*)&cf_2_gpio);
    nvm_parameter_read(RD_ONLY_DATA,NVM_GPIO_ENG_CF1_2,read_len_from_nvm_idf(NVM_GPIO_ENG_CF1_2,RD_ONLY_DATA),(uint8_t*)&cf1_2_gpio);
    nvm_parameter_read(RD_ONLY_DATA,NVM_GPIO_ENG_SEL_2,read_len_from_nvm_idf(NVM_GPIO_ENG_SEL_2,RD_ONLY_DATA),(uint8_t*)&sel_2_gpio);
    uint8_t *fl_ptr =(uint8_t *)  custom_os_malloc(Flw_range*sizeof(uint8_t));
    size_t read_len = read_len_from_nvm_idf(NVM_FLOW_LUT_DATA, RD_ONLY_DATA);
    nvm_parameter_read(RD_ONLY_DATA, NVM_FLOW_LUT_DATA, read_len_from_nvm_idf(NVM_FLOW_LUT_DATA,RD_ONLY_DATA),fl_ptr);
    memcpy(fr_lut_60mlpl_max3760,fl_ptr, read_len);
    custom_os_free(fl_ptr);
    fl_ptr=NULL;
    if(nvm_vers_num==1)
    {
        uint8_t *ptr = custom_os_malloc(TIME_LUT_BYTE_SIZE);

        nvm_parameter_read(RD_ONLY_DATA,NVM_ENERGY_TIME_LUT_DATA, read_len_from_nvm_idf(NVM_ENERGY_TIME_LUT_DATA,RD_ONLY_DATA), ptr);

        nvm_tim_lut_val.tim_var1 = *(uint32_t*)&ptr[0];
        nvm_tim_lut_val.tim_var2 = *(uint32_t*)&ptr[4];
        nvm_tim_lut_val.tim_var3 = *(uint16_t*)&ptr[8];
        nvm_tim_lut_val.tim_var4 = *(uint16_t*)&ptr[10];
        nvm_tim_lut_val.tim_var5 = *(uint16_t*)&ptr[12];
        nvm_tim_lut_val.tim_var6 = *(uint32_t*)&ptr[14];

        ESP_LOGW(TAG,"var1: %u", nvm_tim_lut_val.tim_var1);
        ESP_LOGW(TAG,"var2: %u", nvm_tim_lut_val.tim_var2);
        ESP_LOGW(TAG,"var3: %u", nvm_tim_lut_val.tim_var3);
        ESP_LOGW(TAG,"var4: %d", nvm_tim_lut_val.tim_var4);
        ESP_LOGW(TAG,"var5: %d", nvm_tim_lut_val.tim_var5);
        ESP_LOGW(TAG,"var6: %u", nvm_tim_lut_val.tim_var6);
        custom_os_free(ptr);
        ptr=NULL;
    }
    else if(nvm_vers_num>=2)
    {
        uint8_t *ptr = custom_os_malloc(TIME_LUT_BYTE_SIZE);
        ESP_LOGW(TAG,"Time_changes");
        nvm_parameter_read(RD_ONLY_DATA, NVM_ENERGY_TIME_LUT_DATA_VER_2, read_len_from_nvm_idf(NVM_ENERGY_TIME_LUT_DATA_VER_2,RD_ONLY_DATA), ptr);
        nvm_tim_lut_val.tim_var1=(ptr[0]|(ptr[1]<<8)|(ptr[2]<<16)|(ptr[3]<<24));             //32 bits
        nvm_tim_lut_val.tim_var2 = (ptr[4]|(ptr[5]<<8));                                     //16 bits
        nvm_tim_lut_val.tim_var3 = (ptr[6]|(ptr[7]<<8));                                     //16 bits
        nvm_tim_lut_val.tim_var4 = (ptr[8]|(ptr[9]<<8));                                     //16 bits
        nvm_tim_lut_val.tim_var5 = (ptr[10]|(ptr[11]&0x3F)<<8);                              //14 bits
        nvm_tim_lut_val.tim_var6 = (((ptr[11]&0xC0)>>6)|(ptr[12]<<2)|((ptr[13]&0x0F)<<10));  //14 bits
        nvm_tim_lut_val.tim_var7 = (((ptr[13]&0xF0)>>4)|(ptr[14]<<4)|((ptr[15]&0x3)<<12));   //14 bits
        nvm_tim_lut_val.tim_var8 = (((ptr[15]&0xFC)>>2)|((ptr[16]&0x3F)<<6));                //12 bits
        nvm_tim_lut_val.tim_var9 = (((ptr[16]&0xC0)>>6)|(ptr[17]<<2)|((ptr[18]&0x03)<<10));  //12 bits
        nvm_tim_lut_val.tim_var10 = (((ptr[18]&0xFC)>>2)|((ptr[19]&0X3F)<<6));               //12 bits
        nvm_tim_lut_val.tim_var11 = (((ptr[19]&0xC0)>>6)|(ptr[20]<<2)|((ptr[21]&0x03)<<10)); //12 bits
        //nvm_tim_lut_val.tim_var12 = ((ptr[22]&0xFC>>2)|(ptr[23]&0x3F<<6));

        ESP_LOGW(TAG,"var1: %u", nvm_tim_lut_val.tim_var1);
        ESP_LOGW(TAG,"var2: %u", nvm_tim_lut_val.tim_var2);
        ESP_LOGW(TAG,"var3: %u", nvm_tim_lut_val.tim_var3);
        ESP_LOGW(TAG,"var4: %d", nvm_tim_lut_val.tim_var4);
        ESP_LOGW(TAG,"var5: %d", nvm_tim_lut_val.tim_var5);
        ESP_LOGW(TAG,"var6: %u", nvm_tim_lut_val.tim_var6);
        ESP_LOGW(TAG,"var7: %u", nvm_tim_lut_val.tim_var7);
        ESP_LOGW(TAG,"var8: %u", nvm_tim_lut_val.tim_var8);
        ESP_LOGW(TAG,"var9: %u", nvm_tim_lut_val.tim_var9);
        ESP_LOGW(TAG,"var10: %d", nvm_tim_lut_val.tim_var10);
        ESP_LOGW(TAG,"var11: %d", nvm_tim_lut_val.tim_var11);
        //ESP_LOGW(TAG,"var12: %d", nvm_tim_lut_val.tim_var12);

        custom_os_free(ptr);
        ptr=NULL;

    }
    #endif
    platform_gpio_install_isr_service(0);
    
    #ifdef SWB_MODE
    nvm_parameter_read(RD_ONLY_DATA,NVM_BATTRY_ADC,read_len_from_nvm_idf(NVM_BATTRY_ADC, RD_ONLY_DATA),(uint8_t*)&drv_pin.adc_pin);
    nvm_parameter_read(RD_ONLY_DATA,NVM_LOAD_CELL_BASE_PIN,read_len_from_nvm_idf(NVM_LOAD_CELL_BASE_PIN, RD_ONLY_DATA),(uint8_t*)&base_pin);
    nvm_parameter_read(RD_ONLY_DATA,NVM_LOAD_CELL_SCL,read_len_from_nvm_idf(NVM_LOAD_CELL_SCL, RD_ONLY_DATA),(uint8_t*)&ld_scl);
    nvm_parameter_read(RD_ONLY_DATA,NVM_LOAD_CELL_SDA,read_len_from_nvm_idf(NVM_LOAD_CELL_SDA, RD_ONLY_DATA),(uint8_t*)&ld_sda);
    nvm_parameter_read(RD_ONLY_DATA,NVM_STANDBY_GPIO,read_len_from_nvm_idf(NVM_STANDBY_GPIO, RD_ONLY_DATA),(uint8_t*)&drv_pin.stndby_gpio);
    nvm_parameter_read(RD_ONLY_DATA,NVM_CHARGE_GPIO,read_len_from_nvm_idf(NVM_CHARGE_GPIO, RD_ONLY_DATA),(uint8_t*)&drv_pin.charg_gpio);
    nvm_parameter_read(RD_ONLY_DATA,NVM_SWB_RST_BTN,read_len_from_nvm_idf(NVM_SWB_RST_BTN, RD_ONLY_DATA),(uint8_t*)&drv_pin.rst_btn_swb);
    nvm_parameter_read(RD_ONLY_DATA,NVM_I2C_SDA,read_len_from_nvm_idf(NVM_I2C_SDA, RD_ONLY_DATA),(uint8_t*)&drv_pin.i2c_sda);
    nvm_parameter_read(RD_ONLY_DATA,NVM_I2C_SCL,read_len_from_nvm_idf(NVM_I2C_SCL, RD_ONLY_DATA),(uint8_t*)&drv_pin.i2c_scl);
    nvm_parameter_read(RD_ONLY_DATA,NVM_SWB_TEMP,read_len_from_nvm_idf(NVM_SWB_TEMP, RD_ONLY_DATA),(uint8_t*)&drv_pin.swb_temp);
    nvm_parameter_read(RD_ONLY_DATA,NVM_SWB_BUZZ,read_len_from_nvm_idf(NVM_SWB_BUZZ, RD_ONLY_DATA),(uint8_t*)&drv_pin.swb_buzz);
    nvm_parameter_read(RD_ONLY_DATA,NVM_SWB_LED,read_len_from_nvm_idf(NVM_SWB_LED, RD_ONLY_DATA),(uint8_t*)&drv_pin.swb_led);
    nvm_parameter_read(NVM_DATA,NVM_COMMIT_CNT,read_len_from_nvm_idf(NVM_COMMIT_CNT, NVM_DATA),(uint8_t*)&nvm_commit_cnt);
    ESP_LOGI(TAG," btry adc: %d ldbase_pin %d ld_sda: %d ld_scl: %d stnb: %d charg: %d rst_btn: %d\n",drv_pin.adc_pin,base_pin,ld_sda,ld_scl,drv_pin.stndby_gpio,drv_pin.charg_gpio,drv_pin.rst_btn_swb);
    nvm_parameter_read(RD_ONLY_DATA,NVM_I2C1_SDA,read_len_from_nvm_idf(NVM_I2C1_SDA, RD_ONLY_DATA),(uint8_t*)&drv_pin.i2c_sda2);
    nvm_parameter_read(RD_ONLY_DATA,NVM_I2C1_SCL,read_len_from_nvm_idf(NVM_I2C1_SCL, RD_ONLY_DATA),(uint8_t*)&drv_pin.i2c_scl2);
    ESP_LOGI(TAG,"i2c_sda: %d i2c_scl: %d i2c_sda2: %d i2c_scl2: %d  swb_temp: %d swb_buzz:%d swb_single_led: %d nvm_cnt: %d\n",drv_pin.i2c_sda,drv_pin.i2c_scl,drv_pin.i2c_sda2,drv_pin.i2c_scl2,drv_pin.swb_temp,drv_pin.swb_buzz,drv_pin.swb_led,nvm_commit_cnt);

    nvm_parameter_read(RD_ONLY_DATA,NVM_SWB_INT1,read_len_from_nvm_idf(NVM_SWB_INT1, RD_ONLY_DATA),(uint8_t*)&drv_pin.intr_1);
    nvm_parameter_read(RD_ONLY_DATA,NVM_SWB_INT2,read_len_from_nvm_idf(NVM_SWB_INT2, RD_ONLY_DATA),(uint8_t*)&drv_pin.intr_2);
    ESP_LOGI(TAG,"accl_intr_1: %d, accl_intr_2: %d\n",drv_pin.intr_1,drv_pin.intr_2);
   #endif  
    load_cell_pin_update(base_pin,ld_scl,ld_sda);
//#ifndef SWB_MODE 
//#ifdef SKT_MODE
if(hardware_type == 0|| hardware_type == 6 || hardware_type == 1 || hardware_type == 5 || hardware_type==2) //SKT
{
#ifndef SWB_MODE
#if defined(RED_ENABLE)
    if (hardware_version <= 2){
        r_led=1; //v2
        g_led=1;//v2
    }
    else{
        r_led=22;
        g_led=23;
    }
#else
    r_led=22;
    g_led=23;

#endif
#ifdef SPNL_MODE
   printf("Energy_drv_init\n");
    enrg_drv_init(cf_1_gpio,cf1_1_gpio,sel_1_gpio,curr_ref_param,vol_ref_param,pow_ref_param,0);//inv
    cf_2_gpio=27,cf1_2_gpio=5;
    enrg_drv_init(cf_2_gpio,cf1_2_gpio,sel_2_gpio,curr_ref_param,vol_ref_param,pow_ref_param,1);//raw
    smart_pnl_init();
    pnl_gpio_init();
     b_led=12;
#else
    enrg_drv_init(cf_gpio,cf1_gpio,sel_gpio,curr_ref_param,vol_ref_param,pow_ref_param,0);
    /*
       cf_2_gpio=2,cf_2_gpio=5;
       enrg_drv_init(cf_1_gpio,cf1_1_gpio,sel_1_gpio,curr_ref_param,vol_ref_param,pow_ref_param,0);
       enrg_drv_init(cf_2_gpio,cf_2_gpio,sel_2_gpio,curr_ref_param,vol_ref_param,pow_ref_param,1);
       smart_pnl_init();*/
    relay_init(relay_gpio,&relay_cb,0);
#endif    
#if defined(SKT5AU_DEMO_BUILD)
    b_led=9;
    r_led=2;
#elif defined(SKT5AP_DEMO_BUILD)
    b_led=9;
    r_led=2;
    mosfet_init(MOSFET_PORT_1_PIN,MOSFET_PORT_2_PIN);
    grn_led_int(GRN_LED_PIN);
    usb_dflt_flg_nvm();
#else
    //relay_sts_led_init(r_led);
#endif

#ifndef SPNL_MODE
    relay_sts_led_init(r_led,g_led);
#endif
#endif
    printf("before led init ");
    led_init(b_led);
    printf("after led init ");
#ifndef SPNL_MODE
    printf("after led init ");
    //butt_gpio=10;
    button_init(butt_gpio,button_glitch);
/*
    gpio_config_t pshold_cfg = {
        .pin_bit_mask = (1ULL << STM660_PSHOLD_PIN),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };

    gpio_config(&pshold_cfg);

    //-----------------------------------------
    // Latch power ON
    //-----------------------------------------
    gpio_set_level(STM660_PSHOLD_PIN, 1);
*/
#endif
    //#if (defined SWH_MODE) || (defined SAC_MODE)
    //#ifdef SWH_MODE
#ifdef vidyuraksha
    temp_drv_gpio_init(15); //temp gipo pin for vidhyuraksha
    //custom_os_timer_create(&smoke_rst_tmr_hndl,10000,&smoke_set_cb,"smoke_rst_tmr",0,0,0);
    i2c_master_init(32,33);
    gpio_exp_init();
    smoke_detect_gpio_init();
    energy_ic_vr_init();
#endif
#ifdef STM_VID
    smoke_detect_gpio_init();
#endif
#ifndef SWB_MODE
    if(hardware_type == 1)
    {

        flow_sensor_drv_init(flow_gpio,flow_litre_count);
        temp_drv_gpio_init(temp_gpio);
    }
    //#endif
    // temp_drv_gpio_init(temp_gpio);
    //#endif

    if(hardware_type == 6)
    {
        temp_drv_gpio_init(temp_gpio);
    }
    //nvm_read_check(NVM_ENERGY_LUT_DATA_1);

#endif
}

/*void pnl_hardware_config()
  {
   uint16_t curr_ref_param;
    uint32_t vol_ref_param;
    uint32_t pow_ref_param;
 
    nvm_parameter_read(RD_ONLY_DATA,NVM_GPIO_ENG_CF_1,read_len_from_nvm_idf(NVM_GPIO_ENG_CF_1, RD_ONLY_DATA),(uint8_t*)&cf_1_g
    nvm_parameter_read(RD_ONLY_DATA,NVM_GPIO_ENG_CF1_1,read_len_from_nvm_idf(NVM_GPIO_ENG_CF1_1, RD_ONLY_DATA),(uint8_t*)&cf1_
    nvm_parameter_read(RD_ONLY_DATA,NVM_GPIO_ENG_SEL_1,read_len_from_nvm_idf(NVM_GPIO_ENG_SEL_1, RD_ONLY_DATA),(uint8_t*)&sel_
    nvm_parameter_read(RD_ONLY_DATA,NVM_GPIO_ENG_CF_2,read_len_from_nvm_idf(NVM_GPIO_ENG_CF_2, RD_ONLY_DATA),(uint8_t*)&cf_2_g
    nvm_parameter_read(RD_ONLY_DATA,NVM_GPIO_ENG_CF1_2,read_len_from_nvm_idf(NVM_GPIO_ENG_CF1_2, RD_ONLY_DATA),(uint8_t*)&cf1_
    nvm_parameter_read(RD_ONLY_DATA,NVM_GPIO_ENG_SEL_2,read_len_from_nvm_idf(NVM_GPIO_ENG_SEL_2, RD_ONLY_DATA),(uint8_t*)&sel_
    nvm_parameter_read(RD_ONLY_DATA,NVM_REFERENCE_PARAM_CUR,read_len_from_nvm_idf( NVM_REFERENCE_PARAM_CUR),(uint8_t*)&curr_re
    nvm_parameter_read(RD_ONLY_DATA, NVM_REFERENCE_PARAM_VOL,read_len_from_nvm_idf(NVM_REFERENCE_PARAM_VOL, RD_ONLY_DATA),(uin
    nvm_parameter_read(RD_ONLY_DATA,NVM_REFERENCE_PARAM_POWER,read_len_from_nvm_idf(NVM_REFERENCE_PARAM_POWER, RD_ONLY_DATA),(
    }*/
}
#if 0
void uart_config(){
    uart_config_t uart_config = {
        .baud_rate = 115200,      // Set your desired baud rate.
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE
    };

    // Install the UART driver with the specified configuration and GPIO pins.
    uart_driver_install(UART_NUM, 256, 0, 0, NULL, 0);
    uart_param_config(UART_NUM, &uart_config);
    uart_set_pin(UART_NUM, TX_PIN, RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);

    // Now, you can use UART for communication.
    ESP_LOGW("UART_OUTPUT","TX_PIN == %d RX_PIN == %d",TX_PIN,RX_PIN);
    ESP_LOGW("TAG","Heap avil:%d:%d\n",get_free_heap_size(),get_largest_free_block(MALLOC_CAP_8BIT));
    //printf("MAXX %d\n",MBEDTLS_SSL_IN_CONTENT_LEN);
    
}
#endif
uint32_t prvs_value=0;

void up_time_tmr_cb(){
    uint32_t curr_value= xTaskGetTickCount();
    uint32_t uptime_param=0;
    uint32_t svr_curr_build_num;
    size_t msg_len=56;
    uint8_t cnt_sts=0;
    extern volatile uint8_t https_ota_state;
    extern volatile uint8_t svr_ota_fld_cnt;
    extern volatile uint8_t svr_ota_fld_reasn;
    nvm_parameter_read(NVM_DATA,NVM_BUILD_NUM,read_len_from_nvm_idf(NVM_BUILD_NUM, NVM_DATA),(uint8_t*)&svr_curr_build_num);
#ifndef SWB_MODE
    nvm_parameter_read(NVM_DATA,NVM_REM_OTA_DUR,read_len_from_nvm_idf(NVM_REM_OTA_DUR,NVM_DATA),(uint8_t*)&rem_ota_mins);
#endif
    uint8_t ret = nvm_parameter_read(NVM_DATA,NVM_TOTAL_ON_DUR,read_len_from_nvm_idf(NVM_TOTAL_ON_DUR,NVM_DATA),(uint8_t*)&uptime_param);
    if(ret == NVM_SUCCESS)
    {
        uptime_param = uptime_param + ((curr_value-prvs_value)/1000);
        //ESP_LOGI(TAG,"uptime %u ",uptime_param);
        prvs_value=curr_value;
        //nvm_parameter_write(NVM_DATA,NVM_TOTAL_ON_DUR,read_len_from_nvm_idf(NVM_TOTAL_ON_DUR,NVM_DATA),(uint8_t*)&uptime_param);
    }
    else{
        ESP_LOGI(TAG,"upt_err");
#ifdef SVR_OTA_ENB
    if((((svr_ota_fld_reasn == 1)||(svr_ota_fld_reasn == 3))||(svr_ota_fld_cnt < 3))&&((https_ota_state == ESP_HTTPS_OTA_INIT) ||(https_ota_state == ESP_HTTPS_OTA_FAIL)))
    {
        ESP_LOGI(TAG,"1_svr_ota_fld_cnt:%d",svr_ota_fld_cnt);
        if((rem_ota_mins >= 3)&&(factory_details.build_num < svr_curr_build_num))
        {
            for(int i=0;i<MAX_INTF;i++){
                if(get_con_sts(i) == 1){
                    if(get_auth_sts(i) && get_app_id_via_intf(i) != 253)
                    {
                        ESP_LOGE(TAG,"cnt sts %d %d\n",cnt_sts, i);
                        cnt_sts++;
                    }
                }
            }
            ESP_LOGW(TAG,"cnt sts %d\n",cnt_sts);
            rem_ota_mins = 0;
            nvm_parameter_write(NVM_DATA,NVM_REM_OTA_DUR,read_len_from_nvm_idf(NVM_REM_OTA_DUR,NVM_DATA),(uint8_t*)&rem_ota_mins);
            if(cnt_sts == 0 && (Router_connection.router_conn_success == 1) && (pairing_mode_enable != 1) && (connectivity_mode.wifi_sta_mode == 1) && (ota_db.url != 0))//webskt + url len!=0
            {
                extern uint8_t bin_update_flag;
#if 0
                //bin_update_flag = 1;
                ble_stop();
                dc_reset_flag=GRANTED;
                websocket_app_close();
                for(uint8_t i=0;i<5;i++){
                    client_socket_close(i);}
                //os_task_delete(xMulti_serverHandle);
                //xMulti_serverHandle=NULL;
                mdns_free();
#endif
                //sta close
                uint8_t * msg_pld = custom_os_malloc(4 + msg_len);
                msg_pld[0]=0;
                msg_pld[1]=18;
                msg_pld[2]=0;
                msg_pld[3]=0;
                memcpy(msg_pld+4,&ota_db,sizeof(svr_firm_upd_req_info));
                ESP_LOGI(TAG,"----- URL %s LEN %d %d, binsize %d build_num %d",ota_db.url,ota_db.url_len,ota_db.total_binsize,ota_db.build_num,bin_update_flag);
                ESP_LOGI(TAG,"svr_bld_num:%d\n curr_build_num:%d\n sta_conn_cnt:%d\n ble_connected_user_cnt:%d\n wifi_sta_mode:%d\n pairing.mode.status:%d\n ota_state:%d\n",svr_curr_build_num,factory_details.build_num,sta_conn_cnt(),ble_connected_user_cnt(),connectivity_mode.wifi_sta_mode,pairing_mode_enable,https_ota_state);

                queue_event_send(WIFI_BLE_HDLR,SVR_FIRM_UPD_REQ,(void*)msg_pld,((4+msg_len)>>2),IPC_THREAD_CONTEXT,PLD_PRESENT,IPC_PLD_FREE_REQ,message_queue);
            }
            else
            {
                ESP_LOGI(TAG,"svr_bld_num:%d\n curr_build_num:%d\n sta_conn_cnt:%d\n ble_connected_user_cnt:%d\n wifi_sta_mode:%d\n pairing.mode.status:%d\n ota_state:%d\n",svr_curr_build_num,factory_details.build_num,sta_conn_cnt(),ble_connected_user_cnt(),connectivity_mode.wifi_sta_mode,pairing_mode_enable,https_ota_state);
                ESP_LOGI(TAG,"Conditions !satisfied periodic time updated");
                rem_ota_mins++;
                ESP_LOGI(TAG,"remaining ota time:%d",(4 - rem_ota_mins));
                nvm_parameter_write(NVM_DATA,NVM_REM_OTA_DUR,read_len_from_nvm_idf(NVM_REM_OTA_DUR,NVM_DATA),(uint8_t*)&rem_ota_mins);
            }
        }
        else
        {
            if(factory_details.build_num == svr_curr_build_num)
            {
                ESP_LOGI(TAG,"Firmware version is upto date");
                https_ota_state = ESP_HTTPS_OTA_SUCCESS;
            }
            else if(https_ota_state != ESP_HTTPS_OTA_IN_PROGRESS)
            {
                rem_ota_mins++;
                ESP_LOGI(TAG,"remaining ota time:%d",(4 - rem_ota_mins));
                nvm_parameter_write(NVM_DATA,NVM_REM_OTA_DUR,read_len_from_nvm_idf(NVM_REM_OTA_DUR,NVM_DATA),(uint8_t*)&rem_ota_mins);
            }
            else
            {
            }

        }
    }
#endif
}
}

void check_sec_decprt(void);
void  app_main(void)
{
//#if (defined SWH_MODE) || (defined SAC_MODE) || (defined SKT_MODE)
//uint8_t hardware_type;
//nvm_parameter_read(NVM_DATA,NVM_HW_TYPE,read_len_from_nvm_idf(NVM_HW_TYPE, NVM_DATA),(uint8_t*)&hardware_type);
//if(hardware_type == 0 || hardware_type == 6 || hardware_type == 1)
//{
   //  gpio_set_level(5,1);
   //  i2c_master_init();
#ifndef SWB_MODE
    // uart_config_swb();
#endif

#ifdef UART_RX_INPUT
    uart_config_skt();
#if 0
        uart_config_t uart_config = {
        .baud_rate = ECHO_UART_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        //.source_clk = UART_SCLK_DEFAULT,
    };
    int intr_alloc_flags = 0;

#if CONFIG_UART_ISR_IN_IRAM
    intr_alloc_flags = ESP_INTR_FLAG_IRAM;
#endif

    ESP_ERROR_CHECK(uart_driver_install(ECHO_UART_PORT_NUM, BUF_SIZE * 2, 0, 0, NULL, intr_alloc_flags));
    ESP_ERROR_CHECK(uart_param_config(UART_NUM, &uart_config));
    ESP_ERROR_CHECK(uart_set_pin(UART_NUM, ECHO_TEST_TXD, ECHO_TEST_RXD, ECHO_TEST_RTS, ECHO_TEST_CTS));
#endif //if 0
#endif

    os_semph_create(&log_sem,"log_sem");
    os_semph_give(&log_sem);
    os_semph_create(&end_idx_sem,"end_idx_sem");
    os_semph_give(&end_idx_sem);
#ifdef ESP_ENB
    nvm_init(); //NVM*
#endif
    custom_os_timer_create(&uptime_dur,UP_TIME,&up_time_tmr_cb,"Up_time_timer",1,1,0);
    set_ble_pairing_name();
#ifndef SPNL_MODE 
    set_hw_typ();
#endif
    hardware_setup();
    factory_details_read();
#ifndef SWB_MODE
    periodic_prevalue_reset(); 
#endif
    device_power_on=1;
#ifdef HARDWARE_SIM
    {
        ESP_LOGI(TAG,"simulation mode");
    }
#else
    {
        ESP_LOGI(TAG,"Hardware mode");

    }
#endif
    ESP_LOGW(TAG,"Serial num = %s",serial_num);
    ESP_LOGW(TAG,"REV_NUMR :- %d",REVISON_NUMBER);
    svn_rev_num = REVISON_NUMBER;
    //user_param_config.max_flow_time=1;
    //user_param_config.max_volume_usg=2; 
    tx_semaphore_init(); 

    message_queue = xQueueCreate(40, sizeof(controller_event_info));
    controller_queue = xQueueCreate(50, sizeof(controller_event_info));
    rly_queue =  xQueueCreate(30,sizeof(rly_event_info));
#ifdef SWB_MODE
    //notify_queue = xQueueCreate(40, sizeof(controller_event_info));
#endif
#ifdef ESP_ENB
    ESP_ERROR_CHECK(nvs_flash_init());
#endif
#if 0
    esp_err_t err;
    err = nvs_open("storage", NVS_READWRITE, &my_handle);
    if (err != ESP_OK) {
        ESP_LOGI(TAG,"Error (%s) opening NVS handle!\n", esp_err_to_name(err));
    } else {
        ESP_LOGI(TAG,"Flash init Done\n");
    }
#endif
        wdt_rst_check_flag = wdt_fld();
        //if((esp_reset_reason()==ESP_RST_SW||esp_reset_reason()==ESP_RST_INT_WDT||esp_reset_reason()==ESP_RST_TASK_WDT||esp_reset_reason()==ESP_RST_WDT||esp_reset_reason()==ESP_RST_BROWNOUT)||(esp_reset_reason()==ESP_RST_PANIC))

        if( wdt_rst_check_flag == 1)
        {
            ESP_LOGW(TAG,"Wdt_fl_en");
        }

        Read_connectivity_flash_data();
        //app_id_flash_read();
        reset_recovery();
#ifdef WIFI_ENB
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_ap();
    esp_netif_t *netif = esp_netif_create_default_wifi_sta();
    // Set the hostname for the network interface
    esp_netif_set_hostname(netif, (char *) serial_num);
#endif
    uint8_t rest_reason =  wdt_flg_check();
    if(rest_reason == 1)
    {
        uint8_t ret=reset_reason(); 
        restart_time_check(ret);
    }
#ifdef SWB_MODE
     uint8_t rtc_tm_syc=0;
    nvm_parameter_read(NVM_DATA,NVM_RTC_TIME,read_len_from_nvm_idf(NVM_RTC_TIME,NVM_DATA),(uint8_t*)&rtc_tm_syc);
    ESP_LOGW(TAG,"rtc_tm_syc %d",rtc_tm_syc);
    if(esp_reset_reason()==ESP_RST_BROWNOUT|| esp_reset_reason() == ESP_RST_POWERON)
     {
      if(rtc_tm_syc ==0)
    {
        ESP_LOGW(TAG,"RTC set time");
        //set_rtc_to_current_time();
    }
    if(rtc_tm_syc)
    {
        ESP_LOGW(TAG,"RTC set sync");
        uint8_t ret = rtc_esp_time_sync();
        if(ret == 1)
        {
            custom_os_timer_create(&rtc_rty_tmr,5000,&rtc_try_cb,"RTC_Tmr_str",0,1,0);
        }
    }
     }
    

#endif
    offline_handling();
    
    set_alarm_mngr_state(TIME_SYNC_REQ);

    //alrm_sch_mngr_init();
#ifdef ESP_ENB
    validate_cur_ota_partition();
#endif
    read_app_key_info_from_nvm();
    read_admin_info_from_nvm();
    read_user_config_flash_data();
    app_id_store_prov();
    usr_config_flash_read();
#ifndef SWB_MODE
    enrg_sv_pattrn_tmr_create();
#endif
    nvm_parameter_read(NVM_DATA,NVM_STA_SSID,(strlen(router_provisioning.ssid)+1)<<3,(uint8_t*)router_provisioning.ssid);

    //os_task_create(intf_rcv_process_thread, "rx_process",RX_PRIORITY_STACK_SIZE,NULL,RX_PRIORITY,&xrx_Handler,CPU_CORE0);
    xrx_Handler = xTaskCreateStatic(intf_rcv_process_thread,"rx_process",RX_PRIORITY_STACK_SIZE,(void *)1,RX_PRIORITY,xStack_rxpr_thread,&xTaskBuffer_rxpr_thread);

    add_thread_list(RX_PRIORITY_STACK_SIZE,xrx_Handler);
    //xTaskCreatePinnedToCore(intf_tx_process_thread, "tx_process",TX_STACK_SIZE,NULL,TX_PRIORITY,&xtx_Handler,CPU_CORE0);
    xtx_Handler = xTaskCreateStatic(intf_tx_process_thread,"tx_process",TX_STACK_SIZE,(void *)1,TX_PRIORITY,xStack_txpr_thread,&xTaskBuffer_txpr_thread);

    add_thread_list(TX_STACK_SIZE,xtx_Handler);
    //xTaskCreate(log_server, "log_server", 4096, NULL , 1, NULL);
    //os_task_create(log_server, "log_server",DEVICE_LOGG_STACK_SIZE,NULL,DEVICE_LOGG_PRIORITY,&xlog_Handler,CPU_CORE0);
    //xlog_Handler = xTaskCreateStatic(log_server, "log_server",DEVICE_LOGG_STACK_SIZE,(void *)1,DEVICE_LOGG_PRIORITY,xStack_logr_thread,&xTaskBuffer_logr_thread);
    //add_thread_list(DEVICE_LOGG_STACK_SIZE,xlog_Handler);
    //xTaskCreate(gysr_state_hdlr, "gysr_state", 4096, NULL , 3, NULL);
    //os_task_create(ctrl_state_hdlr,"Cntrl_state",CTRL_STATE_STACK_SIZE,NULL,CTRL_STATE_PRIORITY,&xctrl_Handler,CPU_CORE0);
    xctrl_Handler = xTaskCreateStatic(ctrl_state_hdlr,"Cntrl_state",CTRL_STATE_STACK_SIZE,(void *)1,CTRL_STATE_PRIORITY,xStack_ctrl_thread,&xTaskBuffer_ctrl_thread);
    add_thread_list(CTRL_STATE_STACK_SIZE,xctrl_Handler);
    // xTaskCreate(message_state_hdlr, "msg_state", 4096, NULL , 4, NULL);
    //os_task_create(message_state_hdlr, "msg_state",MSG_STATE_STACK_SIZE,NULL,MSG_STATE_PRIORITY,&xmessage_Handler,CPU_CORE0);
    xTaskCreateStatic(message_state_hdlr, "msg_state",MSG_STATE_STACK_SIZE,NULL,MSG_STATE_PRIORITY,xStack_msgs_thread,&xTaskBuffer_msgs_thread);
    add_thread_list(MSG_STATE_STACK_SIZE,xmessage_Handler);
    //xctrl_Handler = xTaskCreateStatic(ctrl_state_hdlr,"Cntrl_state",CTRL_STATE_STACK_SIZE,(void *)1,CTRL_STATE_PRIORITY,xStack_ctrl_thread,&xTaskBuffer_ctrl_thread);
#ifndef SWB_MODE
    os_task_create(rly_state_hdlr,"rly_state",DEVICE_LOGG_STACK_SIZE,NULL,CTRL_STATE_PRIORITY,&xrly_Handler,CPU_CORE0);
    add_thread_list(DEVICE_LOGG_STACK_SIZE,xrly_Handler);
#endif

#ifdef SWB_MODE
    //xTaskCreatePinnedToCore(swb_ctrl_ui_state_hdlr,"swb_ui_sate",SWB_STATE_STACK_SIZE,NULL,SWB_DISPLAY_PRIOTITY,&xswb_ui_Handler,CPU_CORE0);
    //add_thread_list(SWB_STATE_STACK_SIZE,xswb_ui_Handler);
#endif
#ifdef BLE_ENB
    ble_conn_check_tmr_start();
#endif
#ifdef ESP_ENB
    if(get_ota_cur_state())
    {
        ble_ota_begin(); //power off cycles, we need to allocate the memmory 
    }
#endif
#if defined(MBEDTLS_MEMORY_BUFFER_ALLOC_C)
    //mbedtls_platform_set_calloc_free(calloc,free);
    mbedtls_platform_set_calloc_free(os_custom_calloc,os_custom_free);
    prvHeapInit();
#endif

#ifndef SWB_MODE 
if(get_cali_mode())
{
    relay_on_req(0);
}
#endif
#if 0
    uint8_t serv_type=0;
    uint8_t serv_num=0;
    uint8_t cert_ver_num=0;


    nvm_parameter_read(NVM_DATA,NVM_DC_CERT_VER_NUM,read_len_from_nvm_idf(NVM_DC_CERT_VER_NUM),(uint8_t*)&cert_ver_num);
    if (cert_ver_num==0)
    {
        serv_type=1;
        serv_num=0;
        cert_ver_num =1;
        nvm_parameter_write(NVM_DATA,NVM_DC_SERVER_TYPE,read_len_from_nvm_idf(NVM_DC_SERVER_TYPE,NVM_DATA),(uint8_t*)&serv_type);
        nvm_parameter_write(NVM_DATA,NVM_DC_SERVER_VER_NUM,read_len_from_nvm_idf(NVM_DC_SERVER_VER_NUM,NVM_DATA),(uint8_t*)&serv_num);
        nvm_parameter_write(NVM_DATA,NVM_DC_CERT_VER_NUM,read_len_from_nvm_idf(NVM_DC_CERT_VER_NUM,NVM_DATA),(uint8_t*)&cert_ver_num);
    }
#endif 

    alrm_sch_mngr_init();
}

void read_user_config_flash_data()
{
 #ifndef SWB_MODE
    //uint8_t value_check=0;
    uint8_t temp_electrical_malfun_value;
    esp_err_t err;
    //err =  nvs_get_u8(my_handle, "mal_nty_en", &temp_electrical_malfun_value);

    err = nvm_parameter_read(NVM_DATA,NVM_ELECTRICAL_MALFUN_FLAG,\
            read_len_from_nvm_idf(NVM_ELECTRICAL_MALFUN_FLAG,NVM_DATA),&temp_electrical_malfun_value);


    if(err == NVM_SUCCESS)
    {
        electrical_malfun.electrical_malfunc_notify_en = temp_electrical_malfun_value & 0x01;
        ESP_LOGI(TAG,"electl_malfun.electl_malfun_ntfy_en=%d",electrical_malfun.electrical_malfunc_notify_en);
    }
#ifndef SPNL_MODE
    nvm_parameter_read(NVM_DATA,NVM_FLOW_SESSION_DUR,read_len_from_nvm_idf(NVM_FLOW_SESSION_DUR,NVM_DATA), \
            (uint8_t*)&user_gysr_config.flow_session_dur);

    nvm_parameter_read(NVM_DATA,NVM_MAX_VOL_USG_PER_SESSION,read_len_from_nvm_idf(NVM_MAX_VOL_USG_PER_SESSION,NVM_DATA ),(uint8_t*)&user_gysr_config.max_volume_usg);

   //nvm_parameter_read(NVM_DATA,NVM_HOT_WATER_BEYOND,read_len_from_nvm_idf(NVM_HOT_WATER_BEYOND, NVM_DATA),(uint8_t*)&user_gysr_config.hot_water_after_dur_exd);
           // (uint8_t*)&set_skt_periodic_data.notify_on_change_only);
#endif
           //nvm_parameter_read(NVM_DATA,NVM_HOT_WATER_BEYOND,read_len_from_nvm_idf(NVM_HOT_WATER_BEYOND),(uint8_t*)&user_gysr_config.hot_water_after_dur_exd);
    ESP_LOGW("NVM","max_flw_time %d max_vol_usg %d",user_gysr_config.flow_session_dur,user_gysr_config.max_volume_usg);
    //ESP_LOGW("NVM","max_flw_time %d max_vol_usg %d hot_wtr_dur %d",user_gysr_config.flow_session_dur,user_gysr_config.max_volume_usg,user_gysr_config.hot_water_after_dur_exd);     

    nvm_parameter_read(NVM_DATA,NVM_SOCKET_PERIODIC_TIME,read_len_from_nvm_idf(NVM_SOCKET_PERIODIC_TIME,NVM_DATA),\
            (uint8_t*)&set_skt_periodic_data.periodic_time_sec);
            nvm_parameter_read(NVM_DATA,NVM_PLUG_NOTIFY_ON_CHANGE,read_len_from_nvm_idf(NVM_PLUG_NOTIFY_ON_CHANGE,NVM_DATA),\
            (uint8_t*)&set_skt_periodic_data.notify_on_change_only);

#ifdef SPNL_MODE
            if(set_skt_periodic_data.periodic_time_sec == 0||set_skt_periodic_data.notify_on_change_only == 0){
                set_skt_periodic_data.notify_on_change_only=1;
                set_skt_periodic_data.periodic_time_sec=5; 
                nvm_parameter_write(NVM_DATA,NVM_SOCKET_PERIODIC_TIME,read_len_from_nvm_idf(NVM_SOCKET_PERIODIC_TIME,NVM_DATA),\
                        (uint8_t*)&set_skt_periodic_data.periodic_time_sec);
                nvm_parameter_write(NVM_DATA,NVM_PLUG_NOTIFY_ON_CHANGE,read_len_from_nvm_idf(NVM_PLUG_NOTIFY_ON_CHANGE,NVM_DATA),\
                        (uint8_t*)&set_skt_periodic_data.notify_on_change_only);


            }
#endif

    nvm_parameter_read(NVM_DATA,NVM_THRESHOLD_CUR ,read_len_from_nvm_idf(NVM_THRESHOLD_CUR ,NVM_DATA),\
            (uint8_t*)&set_skt_periodic_data.thres_curr_val);

    nvm_parameter_read(NVM_DATA,NVM_THRESHOLD_VOL ,read_len_from_nvm_idf(NVM_THRESHOLD_VOL,NVM_DATA),\
            (uint8_t*)&set_skt_periodic_data.thres_vol_val);


    nvm_parameter_read(NVM_DATA,NVM_THRESHOLD_PWR ,read_len_from_nvm_idf(NVM_THRESHOLD_PWR,NVM_DATA),\
            (uint8_t*)&set_skt_periodic_data.thres_pwr_val);    
    ESP_LOGW("NVM","ntfy_on_chng_only= %d timesec %d thrs_cur%d thrs_vol %d thrs_pwr %d",set_skt_periodic_data.notify_on_change_only,set_skt_periodic_data.periodic_time_sec,set_skt_periodic_data.thres_curr_val,set_skt_periodic_data.thres_vol_val,set_skt_periodic_data.thres_pwr_val );

#if 0
    nvm_parameter_read(NVM_DATA,NVM_GEYS_PERIODIC_TIME,read_len_from_nvm_idf(NVM_GEYS_PERIODIC_TIME, NVM_DATA),\
            (uint8_t*) &set_skt_periodic_data.periodic_time_sec);

    nvm_parameter_read(NVM_DATA,NVM_GYSR_NOTIFY_ON_CHANGE,read_len_from_nvm_idf(NVM_GYSR_NOTIFY_ON_CHANGE ),\
            (uint8_t*)&set_skt_periodic_data.notify_on_change_only);
#endif
    nvm_parameter_read(NVM_DATA, NVM_THRESHOLD_TEMP,read_len_from_nvm_idf(NVM_SOCKET_PERIODIC_TIME,NVM_DATA),\
            (uint8_t*)&periodic_notify_temp.thresh_temp_value);

    nvm_parameter_read(NVM_DATA, NVM_THRESHOLD_FR,read_len_from_nvm_idf(NVM_THRESHOLD_FR,NVM_DATA),\
            (uint8_t*) &periodic_notify_gyser.thresh_flowrate_val);

    ESP_LOGW("NVM","ntfy_on_chng_only= %d timesec %d thrs_temp %d thrs_flw %d",set_skt_periodic_data.notify_on_change_only,set_skt_periodic_data.periodic_time_sec,periodic_notify_temp.thresh_temp_value,periodic_notify_gyser.thresh_flowrate_val);
    //MBEDTLS_SSL_OUT_CONTENT_LEN = 1600;
    //MBEDTLS_SSL_IN_CONTENT_LEN=2500;
    MBEDTLS_SSL_OUT_CONTENT_LEN = 1600;
    MBEDTLS_SSL_IN_CONTENT_LEN=2500;
    ESP_LOGW("KKKK","MMMMMMMM %d %d\n",MBEDTLS_SSL_OUT_CONTENT_LEN,MBEDTLS_SSL_IN_CONTENT_LEN); 
#endif
}

#ifndef SWB_MODE
void read_enrg_pin()
{
    uint8_t cf_gpio=0;
    uint8_t cf1_gpio=0;
    uint8_t sel_gpio=0;
    uint16_t curr_ref_param=0;
    uint32_t vol_ref_param=0;
    uint32_t pow_ref_param=0;
    nvm_parameter_read(RD_ONLY_DATA,NVM_GPIO_ENG_CF,read_len_from_nvm_idf(NVM_GPIO_ENG_CF,RD_ONLY_DATA),(uint8_t*)&cf_gpio);
    nvm_parameter_read(RD_ONLY_DATA,NVM_GPIO_ENG_CF1,read_len_from_nvm_idf(NVM_GPIO_ENG_CF1,RD_ONLY_DATA),(uint8_t*)&cf1_gpio);
    nvm_parameter_read(RD_ONLY_DATA,NVM_GPIO_ENG_SEL,read_len_from_nvm_idf(NVM_GPIO_ENG_SEL,RD_ONLY_DATA),(uint8_t*)&sel_gpio);
    nvm_parameter_read(RD_ONLY_DATA,NVM_REFERENCE_PARAM_CUR,read_len_from_nvm_idf( NVM_REFERENCE_PARAM_CUR,RD_ONLY_DATA),(uint8_t*)&curr_ref_param);
    nvm_parameter_read(RD_ONLY_DATA, NVM_REFERENCE_PARAM_VOL_VER_2,read_len_from_nvm_idf(NVM_REFERENCE_PARAM_VOL_VER_2,RD_ONLY_DATA),(uint8_t*)&vol_ref_param);
    nvm_parameter_read(RD_ONLY_DATA, NVM_REFERENCE_PARAM_POWER,read_len_from_nvm_idf(NVM_REFERENCE_PARAM_POWER,RD_ONLY_DATA),(uint8_t*)&pow_ref_param);
    enrg_drv_init(cf_gpio,cf1_gpio,sel_gpio,curr_ref_param,vol_ref_param,pow_ref_param,0);
}
#endif
#ifdef SVR_OTA_ENB
#pragma GCC pop_options
#endif
