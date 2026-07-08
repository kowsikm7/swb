#ifdef SVR_OTA_ENB
#pragma GCC push_options
#pragma GCC optimize ("O0")
#endif
/******************************************************************************

                            Online C Compiler.
                Code, Compile, Run and Debug C program online.
Write your code in this editor and press "Run" button to compile and execute it.

*******************************************************************************/

#include <stdio.h>
#include <time.h>
#include <string.h>
#include <sys/time.h>
#include "platform_api_common.h"
#include "platform_headers.h"

#include "custom_os_timer.h"
#include "custom_os_memory.h"
#include "sntp_sync_time.h"
#include "alrm_sch_cfg.h"
#include "msg_grup_stru.h"
#include "msg_ste_hdlr.h"
#include "msg_enc_dec.h"
#include "event_list.h"
#include "skt_ste_hdlr.h"
#include "pair_conn.h"
#include "nvm_common.h"
#include <math.h>
#ifdef SWB_MODE
#include "swb_ste_hdlr.h"
#endif
////#include "timeval.h"
static const char* TAG = "ALRM";
uint8_t next_schedule_idx;
//nvs_handle_t my_handle;

void* alrm_tmr;
extern volatile uint8_t wdt_rst_check_flag;
// This is NVM Flash memory instanst, TBD: currently mapped to global variable
//s_alarm_sch_cfg alarm_sch_cfg_flash[MAX_ALARM_SCH]= {0};
// A copy has to be moved to Fash after every full updates
s_alarm_sch_cfg alarm_sch_cfg[MAX_ALARM_SCH] = {0};

// A copy has to be moved to Fash after every full updates
s_alarm_sch_time_sorted_list alarm_sch_time_sorted_list[MAX_ALRM_SORTED_LIST_CNT] = {0};

// A copy has to be moved to Fash after every full updates
s_alarm_sch_idx_list alarm_sch_idx_sorted_list[MAX_ALRM_SORTED_LIST_CNT] = {0};

volatile uint8_t sorted_list_alrm_count;

// When this is set, flash write is required.
uint8_t alrm_sch_cfg_dirty_flag = 0;
volatile uint32_t alrm_end_time[MAX_ALARM_SCH]={0};

//time_t alrm_local_time()
//{
//    time_t local_time;
//    struct timeval tv_lctime;
//    gettimeofday(&tv_lctime, NULL);
//    local_time = tv_lctime.tv_sec;
//    //local_time=get_crnt_time_date_in_epoch();  //U_STM
//    //ESP_LOGE("RTC","alrm_Local_time: %ld",local_time);  //U_STM
//    return local_time;
//
//}

uint8_t get_total_used_alarm_idx()
{
  uint8_t idx_count=0;
  for(int check =0;check<MAX_ALARM_SCH;check++)
  {
      if((alarm_sch_cfg[check].day_time>>11) & 1)
      {
          idx_count++;
          ESP_LOGW(TAG,"checking enabled alarm cnt %d",check);
      }
  }
   return idx_count;
}

void alrm_sch_send_req_to_geyser(s_sch_info *sch_info )
{
    ESP_LOGW(TAG,"gysr turned on on_dur %d",sch_info->time_dur);
#ifndef SWB_MODE
   if(0 != queue_event_send(WIFI_BLE_HDLR,ALARM_HDR,sch_info,sizeof(s_sch_info)>>2,\
                IPC_THREAD_CONTEXT,PLD_PRESENT,IPC_PLD_FREE_REQ,message_queue))
    {
        custom_os_free(sch_info);
    //check send fail status and free the payload
    }
#else
  if(0!=queue_event_send(CTRLR_THREAD,SLP_REQ_TMR_EXPRY,sch_info,sizeof(s_sch_info)>>2,IPC_THREAD_CONTEXT,PLD_PRESENT,IPC_PLD_FREE_REQ,controller_queue))
  {
      custom_os_free(sch_info);
  }
#endif
}


void disable_alrm_removed_id(uint8_t app_id)
{
    for(int index=0;index <MAX_ALARM_SCH;index++)
    {
        if( alarm_sch_cfg[index].app_id == app_id)
        {
            alarm_sch_cfg[index].day_time &= ~(1 << 11); //  disable
#ifdef SWB_MODE
            uint8_t slp_state=NO_SLP_PROCESS;
            rtc_us_cnfg_slp_state= slp_state;
            nvm_parameter_write(NVM_DATA,USER_CONFIG_SLP_STATE,read_len_from_nvm_idf(USER_CONFIG_SLP_STATE,NVM_DATA),(uint8_t*)&slp_state);
            time_t slp_sch_strt_time=0XFF;
            time_t slp_sch_end_time=0XFF;
            rtc_us_cnfg_slp_strt_time= slp_sch_strt_time;
            rtc_us_cnfg_slp_end_time = slp_sch_end_time;
            nvm_parameter_write(NVM_DATA,NVM_USER_CONFIG_SLP_STRT_TIME,read_len_from_nvm_idf(NVM_USER_CONFIG_SLP_STRT_TIME,NVM_DATA),(uint8_t*)&slp_sch_strt_time);
            nvm_parameter_write(NVM_DATA,NVM_USER_CONFIG_SLP_END_TIME,read_len_from_nvm_idf(NVM_USER_CONFIG_SLP_END_TIME,NVM_DATA),(uint8_t*)&slp_sch_end_time);
#endif
            ESP_LOGW(TAG,"disabled %d",app_id);
            alrm_sch_cfg_dirty_flag = 1;
        }
    }
    alrm_sch_copy_and_sort();

    alrm_sch_mngr_start_least_timer();


}


/**
 * @brief start the least timer
 *

 * This function is used to find the least time from the sorted list
x *@note action take place when alarm manager state is TIME SYNCED
 * @param   void
 * @return
 *           - no return
 */
extern e_alarm_manager alrm_state;//VID

void alrm_sch_mngr_start_least_timer()
{
    uint8_t list=0; 

   if(TIME_SYNCED == alrm_state )
    {
        list=alrm_sch_is_sorted_list_non_empty();

        if (list)
        {
            alrm_least_timer_start();
        }
        else
        {

            if( os_timer_is_active(&alrm_tmr ) != pdFALSE )
            {
                alrm_sch_stop_active_sch_timer(); // stop the timer
                uint32_t  *ptr = (uint32_t *) pvTimerGetTimerID(alrm_tmr);
                if(ptr)
                {
                    vTimerSetTimerID(alrm_tmr, NULL );
                    custom_os_free(ptr);
                }

                ESP_LOGW(TAG,"active tmr stpd");
                ESP_LOGI(TAG," no alarm list is found");
            }
            else
            {
                ESP_LOGI(TAG,"no tmr active");
            }

        }

    }
    else
    {
        if(wdt_rst_check_flag==1)
        {
          time_syn_req_noti(1,NOTIFY); 
        }
        else
        {
            time_syn_req_noti(0,NOTIFY);
        }
         ESP_LOGI(TAG,"Time not synced, requested app");
    }

}

/**
 * @brief return 1  sorted list structure is non empty
 *

 * This function is used to check the sorted list is empty or not
 * @param   void
 * @return
 *           - 1 non empty list
 *           - 0 empty list
 */


uint8_t alrm_sch_is_sorted_list_non_empty()
{
    return sorted_list_alrm_count;
}

uint8_t alrm_sch_nvm_update(s_alarm_sch_cfg *write_sch_data,size_t total_size)
{
  nvm_parameter_write(NVM_DATA,NVM_SCHED_CONFIG,read_len_from_nvm_idf(NVM_SCHED_CONFIG, NVM_DATA),(uint8_t*)write_sch_data);
#ifndef SWB_MODE 
  nvm_commit_later(NVM_DATA);
#elif SWB_MODE 
  nvm_commit(NVM_DATA);
#endif
  return 0;
}

void alrm_sch_mngr_init(void)
{
    //uint8_t ret;
    struct tm timeinfo;
    time_t time_check;
    uint16_t get_nvm_sched_len=0;

 custom_os_timer_create(&alrm_tmr,pdMS_TO_TICKS(1000),&alrm_cb_fn,"alarm_timer",0,0,0);
    //    sorted_list_alrm_count = read from NVM
    //    TBD:
    //    load following global ram variables from flash
    //    alarm_sch_cfg
    //    sorted_list_alrm_count
    //    alarm_sch_time_sorted_list
    //    alarm_sch_idx_sorted_listi    
    
    get_nvm_sched_len= read_len_from_nvm_idf(NVM_SCHED_CONFIG,NVM_DATA); //1536 bits 
    printf("Size - %d %d===\n",sizeof(s_alarm_sch_cfg)*8*MAX_ALARM_SCH,get_nvm_sched_len);
    if((sizeof(s_alarm_sch_cfg)*8*MAX_ALARM_SCH) > get_nvm_sched_len)
    {
        assert(0);
    }

    nvm_parameter_read(NVM_DATA,NVM_SCHED_CONFIG,read_len_from_nvm_idf(NVM_SCHED_CONFIG, NVM_DATA),(uint8_t*)alarm_sch_cfg);
    for(int i =0; i<MAX_ALARM_SCH;i++)
    {
        ESP_LOGW(TAG,"%d" ,alarm_sch_cfg[i].day_time);
    }

    alrm_sch_copy_and_sort();
    uint8_t local_time_sync_flag = 0;
    nvm_parameter_read(NVM_DATA,NVM_LOCAL_TIME_SYNC,read_len_from_nvm_idf(NVM_LOCAL_TIME_SYNC, NVM_DATA),(uint8_t*)&local_time_sync_flag);
    if(local_time_sync_flag == 1)
    {
        nvm_parameter_read(NVM_DATA,NVM_ZONE_FLAG,read_len_from_nvm_idf(NVM_ZONE_FLAG, NVM_DATA),(uint8_t*)&timesync_payload.zone_flag);
        nvm_parameter_read(NVM_DATA,NVM_TIME_ZONE,read_len_from_nvm_idf(NVM_TIME_ZONE, NVM_DATA),(uint8_t*)&timesync_payload.time_zone);
        ESP_LOGW(TAG,"timeflag:%d timezone:%d",timesync_payload.zone_flag,timesync_payload.time_zone);
    }
#if 1
    time_check =get_time();
    localtime_r(&time_check,&timeinfo);
    // On WDT scenarios RTC timer are not reseted. those scenarios considered as TIME_SYNCED state to timer
    if(timeinfo.tm_year > (2021-1900))
    {
        set_alarm_mngr_state(TIME_SYNCED);
    }
#endif
//       alrm_sch_mngr_start_least_timer();
}
/**
 * @brief get the index and update the structure
 *
 * This function is used to update the structure in the flash mememory
 *
 * @param   structure data  and respective index
 * @return
 *          no return
 */
void update_by_indx(s_alarm_sch_cfg *sch_req, uint8_t idx)
{
   memcpy(&alarm_sch_cfg[idx], sch_req, sizeof(s_alarm_sch_cfg)); // copied into flash memory structure
   alrm_sch_cfg_dirty_flag = 1;
}


/**
 * @brief disable the index in global and update it in the flash memory also
 *
 * This function is used to disable and update the structure in the flash mememory
 *
 * @param     index
 * @return
 *          no return
 */



void disable_alrm_sch_by_idx(uint8_t idx)
{
    alarm_sch_cfg[idx].day_time &= ~(1 << 11); //  disable
    ESP_LOGW(TAG,"disabled %d",idx);
    alrm_sch_cfg_dirty_flag = 1;

}

/**
 * @brief used to get the free slots avaliable in flash memory structure
 * This function is used to get the available slot idx which is available in the flash memory
 * @param   void
 * @return
 *          new index
*/
uint8_t get_free_slots(void)
{
    uint8_t new_idx=MAX_ALARM_SCH; // Initialize that all slots are full already until we scan 

    for(int check=0;check < MAX_ALARM_SCH;check++)
    {
        if((0 == (alarm_sch_cfg[check].day_time)>>11)&1)
        {
            new_idx=check;
            ESP_LOGW(TAG,"new_idx %d", new_idx);
            break;
        }
    }
    return new_idx;
}
/**
 * @brief  return whether index matched are not
 *
 * This function is used to check the index which is stored in the flash
 * with param index
 * @param  received index
 * @return
 *          - 1 index already exits
 :*          - 0xFF index doesn't exits
 */
uint8_t check_same_idx_n_idx_list(int app_idx,int app_id,uint16_t rly_id)

{

    uint8_t ret=0xFF;

    for(int i =0; i<MAX_ALARM_SCH;i++)  // TBD: get the current max list, may be not possible.
    {

        if(app_idx==alarm_sch_cfg[i].app_idx) // check the enable
        {
            if(app_id==alarm_sch_cfg[i].app_id)  // check for same app id
            {
                if(rly_id == alarm_sch_cfg[i].rly_id)
                {
                ret = i;
                }
                break;
            }
        }
    }

    return ret;
}

/**
 * @brief received payload updated in the structure

 * This function is used to received payload updated in the structure, update the structure in the flash mememory by checking the conditions (EN/DIS), INDEX
 *  @note send the notification to app when the condition fails
 * fail flag is updated when the index matches with existing
 * @param   structure data
 * @return
 *          no return
 */


void  sched_payld_query(s_alarm_sch_cfg *alrm_ptr)
{
     
    memcpy(alrm_ptr,alarm_sch_cfg,(MAX_ALARM_SCH*sizeof(s_alarm_sch_cfg)));
    
}

uint8_t chk_sch_exd_is_act(uint32_t alrm_end_time, uint8_t i)
{
    uint8_t ret=0;
#ifndef SPNL_MODE
    if((get_alarm_mngr_state() ==TIME_SYNCED)&&(chk_reset_sch_exd() == 1))
#endif
#ifdef SPNL_MODE
if(get_alarm_mngr_state() ==TIME_SYNCED)
#endif
        {
        struct tm timeinfo;
        time_t epoch_time = alrm_local_time();
        uint16_t alrm_epc_loc_time=0;
        char strftime_buf[50];
        uint32_t current_weektime_secs=0;
        uint8_t alrm_idx;
        uint16_t dur_wt;
        uint32_t  alrm_st_time_wt;

        localtime_r(&epoch_time, &timeinfo);
        strftime(strftime_buf, sizeof(strftime_buf), "%c", &timeinfo);
        current_weektime_secs =(((DAY_HR*HR_MINS*timeinfo.tm_wday)+(timeinfo.tm_hour*HR_MINS))+timeinfo.tm_min);
        current_weektime_secs=((current_weektime_secs*SECS)+timeinfo.tm_sec);
        ESP_LOGI(TAG,"Sort list cnt %d!!!!!!!!\n",sorted_list_alrm_count);
        ESP_LOGI(TAG,"end time %d crnt time %d day time %d day flg %d epoch tim %d \n",alrm_end_time,current_weektime_secs,alarm_sch_cfg[i].day_time ,alarm_sch_cfg[i].day_flag,alarm_sch_cfg[i].epoch_tm );

        uint16_t curr_eph = (uint16_t)ceil((double)alrm_local_time() / 86400.0);

        if ((alrm_end_time <= current_weektime_secs) && (alarm_sch_cfg[i].day_time & (1 << 11)) &&((alarm_sch_cfg[i].day_flag & (1 << 7)) == 0) && alarm_sch_cfg[i].epoch_tm <= curr_eph)
        {
            disable_alrm_sch_by_idx(i);
            ret=1;
        }
        else
        {
        }
    }
    return ret;

}

#if 0
uint8_t cnft=0;
int test_fun();
int test_fun(){
    int ret=0;
    switch(cnft)
    {
        case 0:
            ret|= 1<<0;
            ret|= 1<<1;
            return ret;
        case 1:
            ret|= 1<<1;
            return ret;
        case 2:
            ret|= 1<<2;
            return ret;
        case 3:
            ret|= 1<<3;
            return ret;
        case 4:
            ret|= 1<<4;
            return ret;
        case 5:
            ret|= 1<<5;
            return ret;
            //return 5;
        case 6:
            ret|= 1<<6;
            return ret;
        case 7:
            ret|= 1<<7;
            return ret;
        default:
            printf("defult\n");
            return 0;
    }
}
#endif


uint16_t alarm_sch_loc_conv(uint16_t alrm_epoch)
{
    uint16_t time_zone=0;
    uint8_t zone_flag=0;
    time_t loc_tim=0;

    nvm_parameter_read(NVM_DATA,NVM_TIME_ZONE,read_len_from_nvm_idf(NVM_TIME_ZONE, NVM_DATA),(uint8_t*)&time_zone);
    nvm_parameter_read(NVM_DATA,NVM_ZONE_FLAG,read_len_from_nvm_idf(NVM_ZONE_FLAG, NVM_DATA),(uint8_t*)&zone_flag);
    if(zone_flag == 1) //1
    {
        loc_tim = alrm_epoch * 86400;//converting days to sec
        alrm_epoch=loc_tim - time_zone;
    }
    else if(zone_flag == 0)
    {
        loc_tim = alrm_epoch * 86400;//converting days to sec
        alrm_epoch=loc_tim + time_zone;
    }
    ESP_LOGI(TAG,"AE %d LT %ld TZ%d ZF%d \n",alrm_epoch,loc_tim, time_zone, zone_flag);
    return alrm_epoch/86400;


}



uint8_t alrm_sch_receive(controller_event_info* payload)
{
    uint8_t ret=0;
    uint8_t  num_of_sched,pass_flag =1;
    uint8_t app_indx,new_idx=0;
    uint8_t idx ,app_id=0;
    uint8_t trans_id , intf;
    uint8_t selected_day=0;
    time_t sched_syncd_time;
    uint16_t rly_id =0;
    s_alarm_sch_cfg *alarm_sch_cfg_tmp;
    time_t alrm_epoch_tm;

    num_of_sched= ((payload->length<<2) -4)/sizeof(s_alarm_sch_cfg);

    printf("num_of_sched %d",num_of_sched);
    if(NULL != payload->pld.pld_ptr)
    {
      trans_id=  (*(uint8_t *)payload->pld.pld_ptr);
      intf =*(uint8_t *)(payload->pld.pld_ptr+1);
        uint8_t local_time_sync_flag = 0;
        nvm_parameter_read(NVM_DATA,NVM_LOCAL_TIME_SYNC,read_len_from_nvm_idf(NVM_LOCAL_TIME_SYNC, NVM_DATA),(uint8_t*)&local_time_sync_flag);
        if(local_time_sync_flag == 1)
        {
        alarm_sch_cfg_tmp = (payload->pld.pld_ptr)+4;
        
        for(int loop =0 ; loop<num_of_sched; loop ++)
        {
            /** performs UTC to Local time */
            (alarm_sch_cfg_tmp+loop)->day_time = convert_time_format ((alarm_sch_cfg_tmp+loop)->day_time, 1);

            app_indx=((alarm_sch_cfg_tmp+loop)->app_idx);
            app_id=((alarm_sch_cfg_tmp+loop)->app_id);

            selected_day =((alarm_sch_cfg_tmp+loop)->day_flag);
#ifdef SWB_MODE
             convert_hour_min_to_epoch((alarm_sch_cfg_tmp+loop)->day_time,(alarm_sch_cfg_tmp+loop)->on_dur,0);
#endif
            //alarm_sch_cfg_tmp->rly_id = test_fun();
            ESP_LOGW(TAG,"day choosen :%d epch %d dur %d rly id %d", selected_day,(alarm_sch_cfg_tmp+loop)->epoch_tm,(alarm_sch_cfg_tmp+loop)->on_dur,alarm_sch_cfg_tmp->rly_id);
            alrm_epoch_tm = (alarm_sch_cfg_tmp+loop)->epoch_tm;
            //printf("alrm_epoch_tm %d",alrm_epoch_tm);

            // TBD: Need to check received app_id is valid ID from connection manager

            // check wether received index (app_idx&app_id) is already available in the list and get that array index as return
        idx=check_same_idx_n_idx_list(app_indx,app_id,rly_id);

            // No same index (app_idx&app_id) already existing 
            if (0xFF == idx)
            {
                ESP_LOGI(TAG,"app id and app idxs was not  existing");

                if(1 == pass_flag)
                {
                    new_idx=get_free_slots(); 
                }
            }
            else
            {
                new_idx = idx;
                ESP_LOGI(TAG,"already app id and app idx was existing");
                ESP_LOGI(TAG,"from flash new idx %d",new_idx);
            }

            if(new_idx < MAX_ALARM_SCH)
            {
                ret++;
                sched_syncd_time= get_time();
                nvm_parameter_write(NVM_DATA,NVM_LAST_SYNC_TIME,read_len_from_nvm_idf(NVM_LAST_SYNC_TIME, NVM_DATA),(uint8_t*)&sched_syncd_time);
                update_by_indx((alarm_sch_cfg_tmp+loop),new_idx );
                ESP_LOGI(TAG,"flash memory updated");
#if 0
                uint8_t hardware_type;
                nvm_parameter_read(NVM_DATA,NVM_HW_TYPE,read_len_from_nvm_idf(NVM_HW_TYPE, NVM_DATA),(uint8_t*)&hardware_type);
                if(hardware_type == 0||hardware_type == 6||hardware_type == 1) //SKT
                {
                }
#endif
#ifndef SWB_MODE 
                sch_upd_curr_dev_sts_noti();
#endif
            }
            else
            {    // fail flag
                pass_flag=0;
                ESP_LOGI(TAG,"slots are full");
            }
        }
        }
        else
        {
            pass_flag=2;
            time_syn_req_noti(0,NOTIFY); 
            ESP_LOGI(TAG,"Time not synced, requested app");
            ESP_LOGE(TAG,"Sche Rcvd Before time Sync");
        }

        // TBD: Copy RAM memory to flash memory
        ESP_LOGI(TAG,"transid sending %d", trans_id); 
        ESP_LOGI(TAG,"intf sending %d", intf); 
#ifndef SWB_MODE     
        alrm_sch_set_response( pass_flag, new_idx, trans_id,intf);
#endif
        custom_os_free(payload->pld.pld_ptr);
    }
    
    return ret;
}



void swap8(uint8_t * xp, uint8_t* yp)
{
    uint8_t temp = *xp;
    *xp = *yp;
    *yp = temp;
}

void swap16(uint16_t * xp, uint16_t* yp)
{
    uint16_t temp = *xp;
    *xp = *yp;
    *yp = temp;
}


volatile uint8_t get_idx_flg=0;

/**
 * @brief sorted list structure gets sorted

 * This function is used to copy the flash memory structure to temp , from temp
 * updated in the sorted list structue in bit wise and sorted
 * @note memory is created for the temp structure  and gets free after loop execution
 * @param   void
 * @return
 *          no
 */

void  alrm_sch_copy_and_sort(void)
{
    uint8_t day_check,min_idx=0;
    //uint8_t ret=0;
    s_alarm_sch_cfg *alarm_sch_cfg_temp;
    s_alarm_sch_cfg *alarm_sch_cfg_temp_1;
    uint8_t i,j=0; 
    // initialize the sort index as zero 
    uint8_t sort_idx=0;

    uint8_t alarm_used_cnt = get_total_used_alarm_idx();
    ESP_LOGW(TAG,"alarm_used_cnt %d",alarm_used_cnt);
    if(alarm_used_cnt)
    {
        // Traverse all schedule list
        for (i=0;i<MAX_ALARM_SCH;i++)
        {
            alarm_sch_cfg_temp_1 = &alarm_sch_cfg[i];  //flash storage to local
            printf("day time alrm %d\n",alarm_sch_cfg_temp_1->day_time);
            if(alarm_sch_cfg[i].day_time & (1<<11)) // check the enable
            {
                alarm_sch_cfg_temp = &alarm_sch_cfg[i];  //flash storage to local
                ESP_LOGW(TAG,"alarm enabled %d %d",i,alarm_sch_cfg_temp->day_time);

                // Decode the day flag and copy each flag as one entry in sorted list
                for(j=0;j<=6;j++)
                {
                    if(alarm_sch_cfg[i].day_flag & (1 << j))
                    {
                        day_check= j ;
                        alarm_sch_time_sorted_list[sort_idx].time_info =((alarm_sch_cfg_temp->day_time) & 0x7FF);
                        alarm_sch_time_sorted_list[sort_idx].time_info |= (day_check << 11);
                        alarm_sch_idx_sorted_list[sort_idx].idx_info=i;
                        ESP_LOGW(TAG,"selected day %d", j);
                        sort_idx ++;
                    }
                }
            }
        }

        sorted_list_alrm_count = sort_idx;

        // sort the unsorted list
        for(i=0;i<sorted_list_alrm_count-1;i++)
        {
            min_idx=i;
            for(j=i+1;j<sorted_list_alrm_count;j++)
            {

                uint64_t j_val  ;
                uint64_t min_idx_val ;
                j_val =  (DAY_HR)*(HR_MINS)*((alarm_sch_time_sorted_list[j].time_info>>11)&0x07);
                j_val += ((alarm_sch_time_sorted_list[j].time_info)&0X1F)*(HR_MINS);
                j_val += ((alarm_sch_time_sorted_list[j].time_info >> 5)&0X3F);

                min_idx_val =  (DAY_HR)*(HR_MINS)*((alarm_sch_time_sorted_list[min_idx].time_info>>11)&0x07);
                min_idx_val += ((alarm_sch_time_sorted_list[min_idx].time_info)&0X1F)*(HR_MINS) ;
                min_idx_val += ((alarm_sch_time_sorted_list[min_idx].time_info >> 5)&0X3F) ;
            
                if(j_val < min_idx_val)
                {

                    if(j_val == min_idx_val)
                    {
                        //printf("in if\n");
                        if(j<min_idx){
                            min_idx=j;}
                    }
                    else
                    {
                        //printf("in else\n");
                        min_idx = j;
                    }

                    //       swap16(&alarm_sch_time_sorted_list[min_idx].time_info, &alarm_sch_time_sorted_list[j].time_info);
                    //     swap8(&alarm_sch_idx_sorted_list[min_idx].idx_info ,&alarm_sch_idx_sorted_list[j].idx_info);
                }

            }
            if(min_idx!=i)
            {
                swap16(&alarm_sch_time_sorted_list[i].time_info, &alarm_sch_time_sorted_list[min_idx].time_info);
                swap8(&alarm_sch_idx_sorted_list[i].idx_info ,&alarm_sch_idx_sorted_list[min_idx].idx_info);
            }
        }

        get_idx_flg=0;

        printf("time:%d:rly:%d:idx:%d\n",alarm_sch_time_sorted_list[i].time_info,alarm_sch_time_sorted_list[i].rly_id,i);
    }
    else
    {
        ESP_LOGW(TAG,"No alarm schedule found");
        sorted_list_alrm_count=0;
    }    

    if(alrm_sch_cfg_dirty_flag)
    {
        alrm_sch_nvm_update(&alarm_sch_cfg[0],sizeof(s_alarm_sch_cfg));
        
    }

    for(uint8_t min=0;min<MAX_ALARM_SCH;min++)
    {
        printf("day time alrm list  %d\n",alarm_sch_cfg[min].day_time);
    }

    ESP_LOGW(TAG,"sorted list count %d", sorted_list_alrm_count);

    for(int i=0;i<sorted_list_alrm_count;i++)
    {

         uint16_t min_idx_val=0;
                min_idx_val =  (DAY_HR)*(HR_MINS)*((alarm_sch_time_sorted_list[i].time_info>>11)&0x07);
                min_idx_val += ((alarm_sch_time_sorted_list[i].time_info)&0X1F)*(HR_MINS) ;
                min_idx_val += ((alarm_sch_time_sorted_list[i].time_info >> 5)&0X3F) ;
                ESP_LOGW(TAG,"sorted weekend mins %d",min_idx_val);
    }


}

void prepare_alrm_sch_info(uint8_t sch_idx, s_sch_info *sch_info, uint16_t norm_dur)
{
    if (0==(alarm_sch_cfg[sch_idx].day_flag &(1<<7)))
    {
        sch_info->repeat_flag_idx =sch_idx;
        ESP_LOGI(TAG,"disabled prepared");
    }
    else
    {
        ESP_LOGW(TAG,"not disabled prepared");
        sch_info->repeat_flag_idx =MAX_ALARM_SCH;
    }
    sch_info->time_dur = ((alarm_sch_cfg[sch_idx].on_dur & (0x7FF)) - (norm_dur));
    //sch_info->inverse_sched_bit= (alarm_sch_cfg[sch_idx].on_dur & 0XFFF);
  //    alarm_sch_cfg[sch_idx].on_dur=alarm_sch_cfg[sch_idx].on_dur & ~(1<<13);
  //   alarm_sch_cfg[sch_idx].on_dur=alarm_sch_cfg[sch_idx].on_dur & ~(1<<14);

    ESP_LOGW(TAG,"sch inv bit %d",alarm_sch_cfg[sch_idx].on_dur & (1<<13));
    ESP_LOGW(TAG,"sch start bit  %d",alarm_sch_cfg[sch_idx].on_dur & (1<<14));
    sch_info->inverse_sched_bit= ((alarm_sch_cfg[sch_idx].on_dur >> 13) & 0X7);
    ESP_LOGW(TAG,"inv_sched_bits %d",sch_info->inverse_sched_bit);
    sch_info->app_id = alarm_sch_cfg[sch_idx].app_id;
    sch_info->rly_id = alarm_sch_cfg[sch_idx].rly_id;
}


uint64_t get_nearest_time(time_t epoch_time, s_sch_info *sch_info)
{
    struct tm timeinfo; 
    uint32_t current_weektime_secs=0;
    uint64_t remaining_time=MAX_ERR_DUR;
    uint32_t left_far_week_time_min=0;
    uint8_t flash_idx=0;
    char strftime_buf[50];
    int i=0;
    uint8_t alrm_idx;
    uint32_t dur_wt;
    uint16_t elapsed_dur=0; 
   uint32_t  alrm_st_time_wt;
   uint32_t alrm_end_time_wt=0;
   uint8_t ret;

    if(sorted_list_alrm_count)
    {


        localtime_r(&epoch_time, &timeinfo);
        strftime(strftime_buf, sizeof(strftime_buf), "%c", &timeinfo);
        ESP_LOGW(TAG,"The current date/time in india is: %s %d", strftime_buf,get_idx_flg);
        current_weektime_secs =(((DAY_HR*HR_MINS*timeinfo.tm_wday)+(timeinfo.tm_hour*HR_MINS))+timeinfo.tm_min);
        current_weektime_secs=((current_weektime_secs*SECS)+timeinfo.tm_sec);


        sch_info->repeat_flag_idx = MAX_ALARM_SCH;


        if(0 == get_idx_flg)
        {
            for(i =0;i<sorted_list_alrm_count;i++)
            {
                alrm_idx =  alarm_sch_idx_sorted_list[i].idx_info;

                dur_wt= (alarm_sch_cfg[alrm_idx].on_dur & 0x7FF);
                dur_wt = dur_wt*60; // check
                
                if(alarm_sch_cfg[alrm_idx].day_time & (1<<11)) // check the enable
                {
                    alrm_st_time_wt =  (DAY_HR)*(HR_MINS)*((alarm_sch_time_sorted_list[i].time_info>>11)&0x07);
                    alrm_st_time_wt += ((alarm_sch_time_sorted_list[i].time_info)&0X1F)*(HR_MINS) ;
                    alrm_st_time_wt += ((alarm_sch_time_sorted_list[i].time_info >> 5)&0X3F) ;
                    alrm_st_time_wt = (alrm_st_time_wt*SECS); //secs
                    alrm_st_time_wt = alrm_st_time_wt;
                    alrm_end_time_wt = alrm_st_time_wt + dur_wt;
                    ESP_LOGE(TAG, "current time %d", current_weektime_secs);
                    ESP_LOGW(TAG,"alarm time %d %d %d %d %d", alrm_st_time_wt,alrm_end_time_wt,dur_wt,(alarm_sch_cfg[alrm_idx].on_dur & 0x7FF),reset_reason());
                    //alrm_end_time[i]=alrm_end_time_wt;
                    ret = chk_sch_exd_is_act(alrm_end_time_wt,alrm_idx);

                    if(!ret){
                    if(current_weektime_secs < alrm_end_time_wt)
                    {
                       if((current_weektime_secs >= alrm_st_time_wt)&& (current_weektime_secs <= alrm_end_time_wt))
                        {
                            elapsed_dur= (current_weektime_secs-alrm_st_time_wt)/60;  // minutes 
                            remaining_time= 0;

                        }
                        else if(alrm_st_time_wt >= current_weektime_secs)
                        {
                            remaining_time= (alrm_st_time_wt - current_weektime_secs);
                        }
                         else if ((current_weektime_secs > alrm_end_time_wt) && 
                                    (current_weektime_secs - alrm_end_time_wt <= 5)) // 5 min grace
                            {
                                remaining_time = 0;
                            }
                        next_schedule_idx=i;
                        get_idx_flg=1;
                            ESP_LOGW(TAG,"alarm time is greater than current  time %d",next_schedule_idx);
                        break ;
                    }
                    else
                    {
                        if( left_far_week_time_min < (current_weektime_secs - alrm_st_time_wt))
                        {
                            left_far_week_time_min = (current_weektime_secs - alrm_st_time_wt);
                            ESP_LOGE(TAG,"alarm tmr less than current time %d",i);
                            get_idx_flg=1;
                        }
                    }
                }
                else
                {
                    ESP_LOGI(TAG,"disabled sche");
                }
             
           
            if(MAX_ERR_DUR == remaining_time)
            {
                remaining_time = ((MAX_WEEKDAY_MINS*SECS) - (left_far_week_time_min));
                ESP_LOGW(TAG, "less tmr:%d",(uint32_t) remaining_time);
                next_schedule_idx=0;
              //  get_idx_flg=1;

            }
                }

        }

    }//for loop closed
    else
    {
        next_schedule_idx++;
        if(next_schedule_idx > sorted_list_alrm_count)
        {
            ESP_LOGW(TAG,"nxt_sch_idx %d",next_schedule_idx);
            next_schedule_idx=0;
        }



        // check previous schedule timer is on going and send notification to geezer 
        /* if(next_schedule_idx)
           {
           prev_sch_idx = next_schedule_idx - 1;
           }
           else
           {
           prev_sch_idx = sorted_list_alrm_count-1;
           }

           alrm_st_time_wt =  (DAY_HR)*(HR_MINS)*((alarm_sch_time_sorted_list[prev_sch_idx].time_info>>11)&0x07);
           alrm_st_time_wt += ((alarm_sch_time_sorted_list[prev_sch_idx].time_info)&0X1F)*(HR_MINS) ;
           alrm_st_time_wt += ((alarm_sch_time_sorted_list[prev_sch_idx].time_info >> 5)&0X3F) ;

           uint16_t time_dur = alarm_sch_cfg[flash_idx].on_dur & (0x3FF);

           if(prev_sch_idx)
           { 

           if(current_weektime_mins < (alrm_st_time_wt + time_dur))
           {

           s_sch_info *sch_info_prev =  malloc(sizeof(s_sch_info));

           prepare_alrm_sch_info(flash_idx, sch_info_prev, (current_weektime_mins - alrm_st_time_wt)  );

           alrm_sch_send_req_to_geyser(sch_info_prev);
           }
        // end of previous scheudle 

        }   */
        alrm_idx =  alarm_sch_idx_sorted_list[next_schedule_idx].idx_info;
        dur_wt= (alarm_sch_cfg[alrm_idx].on_dur & 0x7FF);
        dur_wt = dur_wt*60; // check

        if(alarm_sch_cfg[alrm_idx].day_time & (1<<11)) // check the enable
        {

            alrm_st_time_wt =  (DAY_HR)*(HR_MINS)*((alarm_sch_time_sorted_list[next_schedule_idx].time_info>>11)&0x07);
            alrm_st_time_wt += ((alarm_sch_time_sorted_list[next_schedule_idx].time_info)&0X1F)*(HR_MINS) ;
            alrm_st_time_wt += ((alarm_sch_time_sorted_list[next_schedule_idx].time_info >> 5)&0X3F) ;
            alrm_st_time_wt=(alrm_st_time_wt*SECS);
            alrm_end_time_wt = alrm_st_time_wt + dur_wt;

            ret = chk_sch_exd_is_act(alrm_end_time_wt,alrm_idx);
           ESP_LOGI(TAG,"ST TM %d %d\n",alrm_st_time_wt ,ret);
            if(!ret){
#if 0
            if(alrm_st_time_wt >= current_weektime_secs)
            {
                remaining_time = alrm_st_time_wt - current_weektime_secs;
               ESP_LOGW(TAG, "nxt sch alarm time %d",(uint32_t)remaining_time);
                }
                else if(current_weektime_secs - alrm_st_time_wt <= 5)
                {
                    remaining_time = current_weektime_secs - alrm_st_time_wt;
                    ESP_LOGW(TAG, "else nxt sch alarm time %d",(uint32_t)remaining_time);
                }
                else if((current_weektime_secs >= alrm_st_time_wt)&& (current_weektime_secs <= alrm_end_time_wt))
                {
                    elapsed_dur= (current_weektime_secs-alrm_st_time_wt)/60;  // minutes 
                    remaining_time= 0;

            }
            else
            {
                remaining_time = ((MAX_WEEKDAY_MINS*SECS) - (current_weektime_secs -  alrm_st_time_wt)) ;
            }
            }
#endif
                if (alrm_st_time_wt >= current_weektime_secs) 
                {
                    // Alarm is scheduled later this week
                    remaining_time = alrm_st_time_wt - current_weektime_secs;
                    ESP_LOGW(TAG, "nxt sch alarm time %d", (uint32_t)remaining_time);
                }
                else if ((current_weektime_secs >= alrm_st_time_wt) && (current_weektime_secs <= alrm_end_time_wt)) 
                {
                    // Alarm is currently active
                    elapsed_dur = (current_weektime_secs - alrm_st_time_wt) / 60;  // minutes
                    remaining_time = 0;
                }
                else if ((current_weektime_secs > alrm_end_time_wt) && 
                        (current_weektime_secs - alrm_end_time_wt <= 5)) // 5 min grace
                {
                    // alarm missed recently
                    remaining_time = 0;
                    ESP_LOGI(TAG, "missed sch alarm by %d sec", (uint32_t)(current_weektime_secs - alrm_end_time_wt));
                }
                else
                {
                    // Alarm scheduled next week (wrap-around)
                    remaining_time = ((MAX_WEEKDAY_MINS * SECS) - (current_weektime_secs - alrm_st_time_wt));
                    ESP_LOGW(TAG, "wrap nxt sch alarm time %d", (uint32_t)remaining_time);
                }

            }
        }
        else
        {

            ESP_LOGW(TAG,"alarm disabled");
        }

    }

    flash_idx=alarm_sch_idx_sorted_list[next_schedule_idx].idx_info;
    ESP_LOGW(TAG,"found flash_idx %d nxt sch idx %d", flash_idx,next_schedule_idx);
    prepare_alrm_sch_info(flash_idx, sch_info,elapsed_dur);

    }
    ESP_LOGW(TAG, "rem_time:%d",(uint32_t) remaining_time); 

    return remaining_time;
}

void alrm_sch_stop_active_sch_timer(void)
{
    // TBD: check if timer is active and then do
    os_timer_stop(&alrm_tmr, 0 );

}

void alrm_cb_fn(void* alrm_tmr)
{
    //uint64_t nxt_sch_remain_time=0;

    s_sch_info *sch_info = (s_sch_info *)(uint32_t) pvTimerGetTimerID(alrm_tmr);

    vTimerSetTimerID(alrm_tmr,NULL);
    uint8_t idx=sch_info->repeat_flag_idx;
    ESP_LOGW(TAG, "sch_idx %d",sch_info->repeat_flag_idx);
    alrm_sch_send_req_to_geyser(sch_info);

    if(idx < MAX_ALARM_SCH)
    {
        disable_alrm_sch_by_idx(idx);
        alrm_sch_copy_and_sort();
    }
        alrm_sch_mngr_start_least_timer();
#if 0
        sch_info = custom_os_malloc(sizeof(s_sch_info));

        nxt_sch_remain_time= get_nearest_time(alrm_local_time(), sch_info);
        if(nxt_sch_remain_time !=MAX_ERR_DUR)
        {
            if(alrm_tmr)
            {
                if(nxt_sch_remain_time)
                {
                    // In expiry handler, if we change the time, then  timer will be started automatically
                    if( os_timer_update_config(&alrm_tmr, (nxt_sch_remain_time*1000)/ portTICK_PERIOD_MS,0 )     == pdPASS )
                    {
                        vTimerSetTimerID(alrm_tmr,sch_info);
                        ESP_LOGI(TAG," passed to update the timer..\n");
                    }
                    else
                    {
                        ESP_LOGI(TAG," failed to update the timer..\n");
                    }
                }
                else
                {
                    alrm_sch_send_req_to_geyser(sch_info);
                }
            }
            else
            {
                ESP_LOGI(TAG," invalid alarm timer object ..\n");
            }
        }
#endif
}
uint8_t ovrlp_sch_chk(void)
{
    time_t nxt_hit_tm =0;
    nxt_hit_tm = alrm_local_time();
    uint8_t ret=0;
    //uint32_t occ_ptr_1 = (least_time  & 0X00000000FFFFFFFF);
    //uint32_t occ_ptr_2 = ((((least_time &0XFFFFFFFF00000000)>>32))&0X00000000FFFFFFFF);
    uint8_t alrm_idx=0; uint32_t dur_wt=0;
    uint8_t alrm_nxt_idx=0; uint32_t dur_wt_nxt_idx=0;
    struct tm timeinfo;

    time_t  alrm_st_time_wt=0;
    time_t alrm_end_time_wt=0;
    time_t current_weektime_secs=0;
    char strftime_buf[50];
    localtime_r(&nxt_hit_tm, &timeinfo);
    strftime(strftime_buf, sizeof(strftime_buf), "%c", &timeinfo);
    current_weektime_secs =(((DAY_HR*HR_MINS*timeinfo.tm_wday)+(timeinfo.tm_hour*HR_MINS))+timeinfo.tm_min);
    current_weektime_secs=((current_weektime_secs*SECS)+timeinfo.tm_sec);
    uint32_t  nxt_alrm_st_time_wt=0;
    time_t nxt_alrm_end_time_wt=0;
    uint8_t j=0,day_check;
    uint16_t alrm_schd_tm[MAX_ALARM_SCH]={0};
    s_alarm_sch_cfg *read_sch_data;
    read_sch_data = malloc(sizeof(s_alarm_sch_cfg) * MAX_ALARM_SCH);
    if(read_sch_data != NULL)
    {
        nvm_parameter_read(NVM_DATA,NVM_SCHED_CONFIG,read_len_from_nvm_idf(NVM_SCHED_CONFIG, NVM_DATA),(uint8_t*)read_sch_data);
        s_alarm_sch_cfg *alarm_sch_cfg_temp_1;
        s_alarm_sch_cfg *alarm_sch_cfg_temp;

        for(uint8_t i=0;i<MAX_ALARM_SCH;i++){

            //if(alarm_sch_cfg[i].day_time >> 11 & 0x01){
            //printf("NVM READ %d %d\n",alarm_sch_cfg[i].day_time,read_sch_data[i].day_time);


            dur_wt= (alarm_sch_cfg[i].on_dur & 0x7FF);
            dur_wt = dur_wt*60; // check

            alarm_sch_cfg_temp = &alarm_sch_cfg[i];  //flash storage to local
            // Decode the day flag and copy each flag as one entry in sorted list
            for(j=0;j<=6;j++)
            {
                if(alarm_sch_cfg[i].day_flag & (1 << j))
                {
                    day_check= j ;
                    alrm_schd_tm[i] =((alarm_sch_cfg_temp->day_time) & 0x7FF);
                    alrm_schd_tm[i] |= (day_check << 11);
                    ESP_LOGW(TAG,"selected day %d", j);
                }
            }


            alrm_st_time_wt =  (DAY_HR)*(HR_MINS)*((alrm_schd_tm[i]>>11)&0x07);
            alrm_st_time_wt += ((alrm_schd_tm[i])&0X1F)*(HR_MINS) ;
            alrm_st_time_wt += ((alrm_schd_tm[i] >> 5)&0X3F) ;
            alrm_st_time_wt = (alrm_st_time_wt * SECS); //secs
            alrm_st_time_wt = alrm_st_time_wt;
            alrm_end_time_wt = alrm_st_time_wt + dur_wt;
            uint16_t curr_eph = (uint16_t)ceil((double)alrm_local_time() / 86400.0);
            ESP_LOGI(TAG,"##### alrm schd tm %d idx %d rcd tm %d alrm st tim %ld curn t tim %ld end tm %ld dur %d epcoh %d cur epch %ld st tm %ld dy_epch %d\n",alrm_schd_tm[i],i,alarm_sch_cfg[i].day_time,alrm_st_time_wt , current_weektime_secs, alrm_end_time_wt, dur_wt,alarm_sch_cfg[i].epoch_tm,(get_time()/86400), alrm_st_time_wt,curr_eph);
#if 0

            printf("alrm idx %d alrm next idx %d\n",alrm_idx,alrm_nxt_idx);
            nxt_alrm_st_time_wt =  (DAY_HR)*(HR_MINS)*((alarm_sch_time_sorted_list[j].time_info>>11)&0x07);
            nxt_alrm_st_time_wt += ((alarm_sch_time_sorted_list[j].time_info)&0X1F)*(HR_MINS) ;
            nxt_alrm_st_time_wt += ((alarm_sch_time_sorted_list[j].time_info >> 5)&0X3F) ;
            nxt_alrm_st_time_wt = (nxt_alrm_st_time_wt*SECS); //secs
            nxt_alrm_st_time_wt = nxt_alrm_st_time_wt;
            nxt_alrm_end_time_wt = nxt_alrm_st_time_wt + dur_wt;

            //printf("############## lst tim %d %d alrm end tm %ld edt %s nht %s",occ_ptr_1,occ_ptr_2,alrm_end_time_wt,ctime(&alrm_end_time_wt),ctime(&nxt_hit_tm));
#endif
            //ESP_LOGI(TAG,"#################### [%d] alram strt %ld alrm end %ld curnt tm %ld\n",i,alrm_st_time_wt, alrm_end_time_wt,current_weektime_secs);
            //uint16_t curr_eph = ceil(alrm_local_time()/86400);
            if(( abs((alrm_st_time_wt - current_weektime_secs)) < 3)   && ((alarm_sch_cfg[i].epoch_tm == curr_eph) && alrm_st_time_wt != 0))
            {
//                ESP_LOGI(TAG,"#################### [%d] alram strt %ld alrm end %ld curnt tm %ld\n",i,alrm_st_time_wt, alrm_end_time_wt,current_weektime_secs);
                ret = 1;
            }//}
    }
    }
    return ret;
}

void alrm_least_timer_start(void)
{
    uint64_t least_time=0;

    if( os_timer_is_active(&alrm_tmr ) != pdFALSE )
    {
        alrm_sch_stop_active_sch_timer(); // stop the timer
        uint32_t  *ptr = (uint32_t *) pvTimerGetTimerID(alrm_tmr);
        if(ptr)
        {
            vTimerSetTimerID(alrm_tmr, NULL );
            custom_os_free(ptr);
        }

        ESP_LOGW(TAG,"active tmr stpd");
    }
    else
    {
        ESP_LOGI(TAG,"alarm tmr not active");
    }

    s_sch_info *sch_info = custom_os_malloc(sizeof(s_sch_info));

    least_time= get_nearest_time(alrm_local_time(), sch_info); 
    
    ESP_LOGW(TAG, "least time returned from %d",(uint32_t)least_time); //TBD lld formate print 
    

    if(least_time !=MAX_ERR_DUR)
    {
        if(alrm_tmr)
        {
            vTimerSetTimerID(alrm_tmr, sch_info);

            least_time = least_time * 1000;
            ESP_LOGW(TAG, "least time %d",(uint32_t)least_time); //TBD lld formate print 

            // If next  schedule is now, then start timer for 10ms to get expired sooner
            if(0 == least_time)
            {
                least_time = 10;
            }

            if( os_timer_update_config(&alrm_tmr, (least_time)/ portTICK_PERIOD_MS,0 )
                    == pdPASS )
            {
                ESP_LOGW(TAG,"new tmr updated");

            }
            else
            {
                ESP_LOGW(TAG,"fld to upd tmr");
            }
        }
        else
        { 
            ESP_LOGW(TAG,"invld alarm tmr obj");
        }


#if 0
        if(xTimerStart(&alrm_tmr, 0)!= pdPASS)
        {
            ESP_LOGI(TAG,"failed to start the timer..\n");
        }
        else
        {
            ESP_LOGI(TAG,"alarm timer is started..\n");   
        }
#endif
    }
    
    else
    {
       custom_os_free(sch_info);
       ESP_LOGI(TAG,"alarm mem allocate freed"); 
    }    
}




#ifdef SVR_OTA_ENB
#pragma GCC pop_options
#endif
