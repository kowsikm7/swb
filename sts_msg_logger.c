#ifdef SVR_OTA_ENB
#pragma GCC push_options
#pragma GCC optimize ("O0")
#endif
#if 0
#include <stdio.h>
#include "platform_api_common.h"
#include "platform_headers.h"
#include<string.h>
#include "msg_grup_stru.h"
#include "sts_msg_logger.h"
#include "msg_enc_dec.h"
static const char* TAG_FLASH_STORAGE = "Flash_storage";

//esp_err_t log_err;

//static uint16_t gysr_key_no;
//static uint16_t usg_key_no;

//uint16_t gysr_key_no;
//uint16_t usg_key_no;

void get_gysr_data_from_log(GEEZER_SESSION arr[],uint16_t key_number)
{
    //esp_err_t log_err;
    uint8_t ret=0;
    for(uint8_t i=1;i<=key_number;i++)
   {
    char gysr_key[20]="g_key";
    char key_num[20];
	  sprintf(key_num, "%hu", i);   
    strcat(gysr_key, key_num);
    printf("get key ====%s\n",gysr_key);
    ret=get_gysr_data(&arr[i-1],gysr_key);
    if(ret==1)
    {
        arr[i-1].relay_start_time=0xFFFFFFFF;
    }
   }
}

void erase_gysr_log_index(uint16_t key_number)
{
    esp_err_t log_err;
    char gysr_key[20]="g_key";
    char key_num[20]; 
    sprintf(key_num, "%hu", key_number);   
    strcat(gysr_key, key_num);
    printf("deleted gysr get key ====%s\n",gysr_key);
    log_err=nvs_erase_key(my_handle,gysr_key);
    if(log_err==ESP_OK)
    {
        ESP_LOGI(TAG_FLASH_STORAGE,"gysr Log erased %s",gysr_key);
    }
    else
    {
        ESP_LOGW(TAG_FLASH_STORAGE," Log data not erased %s",gysr_key);
    }      
}

void erase_usg_log_index(uint16_t key_number)
{
    esp_err_t log_err;
    char usg_key[20]="u_key";
    char key_num[20]; 
	  sprintf(key_num, "%hu", key_number);   
    strcat(usg_key, key_num);
    printf("deleted usg get usg key ====%s\n",usg_key);
    log_err=nvs_erase_key(my_handle,usg_key);
    if(log_err==ESP_OK)
    {
      ESP_LOGI(TAG_FLASH_STORAGE,"usg Log erased");
    }
    else
    {
        ESP_LOGW(TAG_FLASH_STORAGE,"usg Log data not erased %s",usg_key);
    }      
}

void erase_log(uint8_t session_type, uint16_t key_number)
{
   esp_err_t log_err;
   if(session_type==1)
   {
   for(uint8_t i=1;i<=key_number;i++)
   {
      char gysr_key[20]="g_key";
      char key_num[20]; 
  	  sprintf(key_num, "%hu", i);   
      strcat(gysr_key, key_num);
      printf("get key ====%s\n",gysr_key);
      log_err=nvs_erase_key(my_handle,gysr_key);
      if(log_err==ESP_OK)
      {
      ESP_LOGI(TAG_FLASH_STORAGE,"gysr Log erased");
      }      
   }
   set_gysr_ses_keys(0);
   }
   else
   {
    char usg_key[20]="u_key";
    for(uint8_t i=1;i<=key_number;i++)
   {
    char key_num[20]; 
	  sprintf(key_num, "%hu", i);   
    strcat(usg_key, key_num);
    log_err=nvs_erase_key(my_handle,usg_key);
    if(log_err==ESP_OK)
    {
      ESP_LOGI(TAG_FLASH_STORAGE,"usg Log erased");
    }    
    
   }
   set_usg_ses_keys(0);
   }

}

void get_usg_data_from_log(USAGE_SESSION arr[],uint16_t key_number)
{
   //esp_err_t log_err;
   uint8_t ret=0;
  for(uint8_t i=1;i<=key_number;i++)
   {
    char key_num[20]; 
    char usg_key[20]="u_key";

	  sprintf(key_num, "%hu", i);   
    strcat(usg_key, key_num);
    printf("get_usg %s\n",usg_key);
    ret=get_usg_data(&arr[i-1],usg_key);
    if(ret==1)
    {
        arr[i-1].geezer_start_time=0xFFFFFFFF;
    }
   }
  } 
  
void log_data(void* data_ptr, uint8_t session_data_type, uint16_t num_of_key)
{
  // esp_err_t log_err;
   char gysr_key[20]="g_key";
   char usg_key[20]="u_key";
   if(session_data_type==1)
   {
    uint16_t gysr_key_no =num_of_key;
    //gysr_key_no = get_gysr_ses_keys(); 
    gysr_key_no++;
    char key_num[20]; 
	  sprintf(key_num, "%hu", gysr_key_no);   
    //char gysr_key[20]= "gysr_key";
    strcat(gysr_key, key_num);
    set_gysr_ses_keys(gysr_key_no);
    printf("key=%s",gysr_key);
    log_gysr_data((GEEZER_SESSION*)data_ptr,gysr_key);
      
   }
  else if(session_data_type==2)
  {
    uint16_t usg_key_no=num_of_key;
    //usg_key_no = get_usg_ses_keys(); 
    usg_key_no++;
    char key_num[20]; 
	  sprintf(key_num, "%hu", usg_key_no);   
    //char usg_key[20]= "usg_key";
    strcat(usg_key, key_num);
    set_gysr_ses_keys(usg_key_no);
    log_gysr_data((GEEZER_SESSION*)data_ptr,usg_key);
  
  }
}
/*
uint8_t log_gysr_data(GEEZER_SESSION* set_gysr_data_ptr, char* key)
{
      esp_err_t log_err;
      
      log_err = nvs_set_blob(my_handle, key, set_gysr_data_ptr, sizeof(GEEZER_SESSION));
       switch (log_err) 
       {
            case ESP_OK:
                ESP_LOGI(TAG_FLASH_STORAGE,"gysr Log added");
                log_err = nvs_commit(my_handle);
                if(log_err==ESP_OK)
                {
                ESP_LOGI(TAG_FLASH_STORAGE,"gysr Log commited");
                return 0 ;
                }
                else
                {
                ESP_LOGE(TAG_FLASH_STORAGE,"gysr Log commit failed");
                return 2;
                }
                break;
                
            case ESP_ERR_NVS_NOT_ENOUGH_SPACE:
                ESP_LOGE(TAG_FLASH_STORAGE,"not enough space for adding usg log");
                return 1;
                break;
                
            default :
                return 3;
                break;
        }
      
}
uint8_t log_usg_data(USAGE_SESSION* set_usg_data_ptr, char* key)
{
      esp_err_t log_err;
      log_err = nvs_set_blob(my_handle, key, set_usg_data_ptr, sizeof(GEEZER_SESSION));
       switch (log_err) 
       {
            case ESP_OK:
                ESP_LOGI(TAG_FLASH_STORAGE,"usg Log added");
                log_err = nvs_commit(my_handle);
                if(log_err==ESP_OK)
                {
                ESP_LOGI(TAG_FLASH_STORAGE,"usg Log commited");
                return 0 ;
                }
                else
                {
                ESP_LOGE(TAG_FLASH_STORAGE,"usg Log commit failed");
                return 2;
                }
                break;
            case ESP_ERR_NVS_NOT_ENOUGH_SPACE:
                ESP_LOGE(TAG_FLASH_STORAGE,"not enough space for adding usg log");
                return 1;
                break;                
            default :
                return 3;
                break;
        }
      
}
*/
uint16_t log_gysr_data(GEEZER_SESSION* set_gysr_data_ptr, uint16_t num_of_key)
{
      esp_err_t log_err;
      char key_num[20];
      //uint16_t gysr_key_no =num_of_key;
      //gysr_key_no = get_gysr_ses_keys(); 
      //gysr_key_no++;
      char gysr_key[20]="g_key";    
      uint16_t temp_key_count=0;
      if(num_of_key>=MAX_LOG)
      {
      log_err = nvs_get_u16(my_handle,"w_g_k", &temp_key_count);
      switch (log_err) 
      {
      case ESP_OK:
      {
        if(temp_key_count==MAX_LOG)
         {
             temp_key_count=0;
           }
        temp_key_count++;
     	  sprintf(key_num, "%hu", temp_key_count);   
        //char gysr_key[20]= "gysr_key";
        strcat(gysr_key, key_num);
        log_err = nvs_set_u16(my_handle, "w_g_k",temp_key_count);
        ESP_LOGI(TAG_FLASH_STORAGE,"GYSER key=%s",gysr_key);
        log_err = nvs_set_blob(my_handle, gysr_key, set_gysr_data_ptr, sizeof(GEEZER_SESSION));
       switch (log_err) 
       {
            case ESP_OK:
                ESP_LOGI(TAG_FLASH_STORAGE,"gysr Log overwritten and added");
                log_err = nvs_commit(my_handle);
                if(log_err==ESP_OK)
                {
                ESP_LOGI(TAG_FLASH_STORAGE,"gysr Log overwritten commited");
                //return 0 ;
                }
                else
                {
                ESP_LOGE(TAG_FLASH_STORAGE,"gysr Log overwritten commit failed");
                //return 2;
                }
                break;
                
            case ESP_ERR_NVS_NOT_ENOUGH_SPACE:
                ESP_LOGE(TAG_FLASH_STORAGE,"not enough space for adding gysr overwritten log");
                //return 1;
                break;
                
            default :
                //return 3;
                printf("in set blob default\n");
                break;
        }
                
        break;
        }
        case ESP_ERR_NVS_NOT_FOUND:
          {
             ESP_LOGI(TAG_FLASH_STORAGE,"wrap around not initalized"); 
             log_err = nvs_set_u16(my_handle, "w_g_k",temp_key_count);
             nvs_commit(my_handle);
             //printf((log_err != ESP_OK) ? "commit Failed!\n" : "commit Done\n");
             break;
          } 
        default :
        break;
      }
      }
      else
      {
      num_of_key++;
   	  sprintf(key_num, "%hu", num_of_key);   
      //char gysr_key[20]= "gysr_key";
      strcat(gysr_key, key_num);
      set_gysr_ses_keys(num_of_key);
      ESP_LOGI(TAG_FLASH_STORAGE,"GYSER key=%s",gysr_key);
      log_err = nvs_set_blob(my_handle, gysr_key, set_gysr_data_ptr, sizeof(GEEZER_SESSION));
       switch (log_err) 
       {
            case ESP_OK:
                ESP_LOGI(TAG_FLASH_STORAGE,"gysr Log added");
                log_err = nvs_commit(my_handle);
                if(log_err==ESP_OK)
                {
                ESP_LOGI(TAG_FLASH_STORAGE,"gysr Log commited");
                //return 0 ;
                }
                else
                {
                ESP_LOGE(TAG_FLASH_STORAGE,"gysr Log commit failed");
                //return 2;
                }
                break;
                
            case ESP_ERR_NVS_NOT_ENOUGH_SPACE:
                ESP_LOGE(TAG_FLASH_STORAGE,"not enough space for adding gysr log");
                //return 1;
                break;
                
            default :
                //return 3;
                break;
        }
      }
        return num_of_key;
      
}

uint16_t log_usg_data(USAGE_SESSION* set_usg_data_ptr, uint16_t num_of_key)
{
      
      esp_err_t log_err;
      char usg_key[20]="u_key";
      //num_of_key++;
      char key_num[20]; 
      uint16_t temp_key_count=0;
      if(num_of_key>=MAX_LOG)
      {
      log_err = nvs_get_u16(my_handle, "w_u_k", &temp_key_count);

      switch (log_err) 
      {
      case ESP_OK:
       if(temp_key_count==MAX_LOG)
        {
        temp_key_count=0;
         }       
        temp_key_count++;
     	  sprintf(key_num, "%hu", temp_key_count);   
        //char gysr_key[20]= "gysr_key";
        strcat(usg_key, key_num);
        log_err = nvs_set_u16(my_handle, "w_u_k",temp_key_count);
        ESP_LOGI(TAG_FLASH_STORAGE,"USG key=%s",usg_key);
        log_err = nvs_set_blob(my_handle, usg_key, set_usg_data_ptr, sizeof(USAGE_SESSION));
       switch (log_err) 
       {
            case ESP_OK:
                ESP_LOGI(TAG_FLASH_STORAGE,"usg Log overwritten and added");
                log_err = nvs_commit(my_handle);
                if(log_err==ESP_OK)
                {
                ESP_LOGI(TAG_FLASH_STORAGE,"usg Log overwritten commited");
                //return 0 ;
                }
                else
                {
                ESP_LOGE(TAG_FLASH_STORAGE,"usg Log overwritten commit failed");
                //return 2;
                }
                break;
                
            case ESP_ERR_NVS_NOT_ENOUGH_SPACE:
                ESP_LOGE(TAG_FLASH_STORAGE,"not enough space for adding overwritten usg log");
                //return 1;
                break;
                
            default :
                //return 3;
                break;
        }
                
        break;
        case ESP_ERR_NVS_NOT_FOUND:
                //printf("The value is not initialized yet!\n");
             log_err = nvs_set_u16(my_handle, "w_u_k",temp_key_count);
             nvs_commit(my_handle);
             break;
        default :
        break;
      }
      }
      else
      {
      num_of_key++;
	    sprintf(key_num, "%hu", num_of_key);   
      //char usg_key[20]= "usg_key";
      strcat(usg_key, key_num);

     set_usg_ses_keys(num_of_key);
     printf("**********%s\n",usg_key);
      printf("*********************storing the data ********************\n");
      log_err = nvs_set_blob(my_handle, usg_key, set_usg_data_ptr, sizeof(USAGE_SESSION));
       switch (log_err) 
       {
            case ESP_OK:
                ESP_LOGI(TAG_FLASH_STORAGE,"usg Log added");
                log_err = nvs_commit(my_handle);
                if(log_err==ESP_OK)
                {
                ESP_LOGI(TAG_FLASH_STORAGE,"usg Log commited");
                //return 0 ;
                }
                else
                {
                ESP_LOGE(TAG_FLASH_STORAGE,"usg Log commit failed");
                //return 2;
                }
                break;
            case ESP_ERR_NVS_NOT_ENOUGH_SPACE:
                ESP_LOGE(TAG_FLASH_STORAGE,"not enough space for adding usg log");
                //return 1;
                break;                
            default :
                //return 3;
                break;
        }
        }
        return num_of_key;
      
}

uint8_t get_gysr_data(GEEZER_SESSION* get_gysr_data_ptr, char* key)
{ 
    esp_err_t log_err;
    //printf("in get gysr data\n");
    size_t required_size = sizeof(GEEZER_SESSION);
    log_err = nvs_get_blob(my_handle,key, get_gysr_data_ptr,&required_size);
    switch (log_err) {
        case ESP_OK:
            ESP_LOGI(TAG_FLASH_STORAGE,"get geyser data from flash done");
            return 0;
            break;
        case ESP_ERR_NVS_NOT_FOUND:
            ESP_LOGW(TAG_FLASH_STORAGE,"geyser session log is not initialized yet!");
            return 1;
            break;


        case ESP_ERR_NVS_INVALID_NAME :
            ESP_LOGW(TAG_FLASH_STORAGE,"geyser  invalid name !");
            return 4;
            break;
        case  ESP_ERR_NVS_INVALID_LENGTH:
            ESP_LOGW(TAG_FLASH_STORAGE,"geyser  invalid LENGTH !");
            return 5;
            break;
        default :
            ESP_LOGW(TAG_FLASH_STORAGE,"***Defeaukt read*");
            return 6;
             break;



    }
}




uint8_t get_usg_data(USAGE_SESSION* get_usg_data_ptr, char* key)
{  
    esp_err_t log_err;
    //printf("in get gysr data\n");
    size_t required_size = sizeof(USAGE_SESSION);
    log_err = nvs_get_blob(my_handle,key, get_usg_data_ptr,&required_size);
    switch (log_err) {
        case ESP_OK:
            ESP_LOGI(TAG_FLASH_STORAGE,"get usage data from flash done");
            return 0;
            break;

        case ESP_ERR_NVS_NOT_FOUND:
            ESP_LOGW(TAG_FLASH_STORAGE,"usage data is not found !");
            return 2;
            break;
        case ESP_ERR_NVS_INVALID_HANDLE:
            ESP_LOGW(TAG_FLASH_STORAGE,"usage data is invalid handle !");
            return 3;
            break;
        case ESP_ERR_NVS_INVALID_NAME :
            ESP_LOGW(TAG_FLASH_STORAGE,"usage  invalid name !");
            return 4;
            break;
        case  ESP_ERR_NVS_INVALID_LENGTH:
            ESP_LOGW(TAG_FLASH_STORAGE,"usgae invalid LENGTH !");
            return 5;
            break;
        default :
            ESP_LOGW(TAG_FLASH_STORAGE,"***Defeaukt read*");
            return 6;
            break;



    }

}

uint16_t get_gysr_ses_keys()
{
    esp_err_t log_err;
    uint16_t gysr_key_no=0;
    log_err=nvs_get_u16(my_handle, "gysr_keys", &gysr_key_no);
    //printf((log_err != ESP_OK) ? "get keys Failed!\n" : " get keys Done\n");
    switch (log_err) 
    {
            case ESP_OK:
                ESP_LOGI(TAG_FLASH_STORAGE,"get_gysr_keys_Done");
                break;
            case ESP_ERR_NVS_NOT_FOUND:
                ESP_LOGW(TAG_FLASH_STORAGE,"The gysr key value is not initialized yet!");
                set_gysr_ses_keys(gysr_key_no);
                break;
            default :
                break;
    }
    return gysr_key_no;
    
}

uint8_t set_gysr_ses_keys(uint16_t key_no)
{
    esp_err_t log_err;
    log_err=nvs_set_u16(my_handle, "gysr_keys", key_no);
    switch (log_err) {
            case ESP_OK:
                ESP_LOGI(TAG_FLASH_STORAGE,"set gyser session key done");
                log_err = nvs_commit(my_handle);
                if(log_err==ESP_OK)
                {
                ESP_LOGI(TAG_FLASH_STORAGE,"gysr key commited");
                return 0 ;
                }
                else
                {
                ESP_LOGE(TAG_FLASH_STORAGE,"gysr key commit failed");
                return 2;
                }          
                break;
            case ESP_ERR_NVS_NOT_ENOUGH_SPACE:
                ESP_LOGE(TAG_FLASH_STORAGE,"No space for setting geysr session key");
                return 1;
                break;
            default :
               return 3;
               break;
        }
}


uint16_t get_usg_ses_keys()
{
    esp_err_t log_err;
    uint16_t usg_key_no=0;
    log_err=nvs_get_u16(my_handle, "usg_keys", &usg_key_no);
    switch (log_err) 
    {
            case ESP_OK:
                ESP_LOGI(TAG_FLASH_STORAGE,"get_usg_keys_Done");
                break;
            case ESP_ERR_NVS_NOT_FOUND:
                ESP_LOGW(TAG_FLASH_STORAGE,"The usg key value is not initialized yet!");
                set_usg_ses_keys(usg_key_no);
                break;
            default :
                //printf("Error (%s) reading!\n", esp_err_to_name(log_err));
                break;
    }
    return usg_key_no;
}
uint8_t set_usg_ses_keys(uint16_t key_no)
{
    esp_err_t log_err;
    log_err=nvs_set_u16(my_handle, "usg_keys", key_no);
    switch (log_err) {
            case ESP_OK:
                ESP_LOGI(TAG_FLASH_STORAGE,"set usage session key done");
                log_err = nvs_commit(my_handle);
                if(log_err==ESP_OK)
                {
                ESP_LOGI(TAG_FLASH_STORAGE,"usg key commited");
                return 0 ;
                }
                else
                {
                ESP_LOGE(TAG_FLASH_STORAGE,"usg key commit failed");
                return 2;
                }          
                break;
            case ESP_ERR_NVS_NOT_ENOUGH_SPACE:
                ESP_LOGE(TAG_FLASH_STORAGE,"No space for setting usage session key");
                return 1;
                break;
            default :
               return 3;
               break;
        }
}
#endif
#ifdef SVR_OTA_ENB
#pragma GCC pop_options
#endif
