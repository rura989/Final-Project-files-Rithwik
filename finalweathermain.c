

#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>
#include "sleep.h"
#include "xil_cache.h"
#include "xil_printf.h"
#include "xparameters.h"
#include "xgpio.h"


#include "ff.h"
#include "xstatus.h"


#include "PmodOLED.h"
#include "PmodHYGRO.h"
#include "PmodNAV.h"
#include "PmodGPS.h"


#ifdef XPAR_XINTC_NUM_INSTANCES
#include "xintc.h"
#define INTC         XIntc
#define INTC_HANDLER XIntc_InterruptHandler
#else
#ifdef XPAR_SCUGIC_0_DEVICE_ID
#include "xscugic.h"
#define INTC         XScuGic
#define INTC_HANDLER XScuGic_InterruptHandler
#endif
#endif


#ifndef BUTTON_DEVICE_ID
#define BUTTON_DEVICE_ID  XPAR_AXI_GPIO_0_DEVICE_ID
#endif

#ifndef SWITCH_DEVICE_ID
#define SWITCH_DEVICE_ID  XPAR_AXI_GPIO_1_DEVICE_ID
#endif

#ifndef LED_DEVICE_ID
#define LED_DEVICE_ID     XPAR_AXI_GPIO_2_DEVICE_ID
#endif
#define LED_CHANNEL 1

#ifndef TIMER_FREQ_HZ
#define TIMER_FREQ_HZ 100000000
#endif

#ifdef XPAR_CPU_CORTEXA9_0_CPU_CLK_FREQ_HZ
#define PERIPHERAL_CLK 100000000
#else
#define PERIPHERAL_CLK XPAR_CPU_M_AXI_DP_FREQ_HZ
#endif


PmodOLED myOled;
PmodHYGRO myHygro;
PmodNAV myNav;
PmodGPS GPS;
XGpio btnGpio;
XGpio swGpio;
XGpio ledGpio;
INTC intc;


static FATFS FatFs;
static FIL Fil;
int sd_mounted = 0;

const u8 orientation = 0x0;
const u8 invert = 0x0;

int SetupInterruptSystem(PmodGPS *InstancePtr, u32 interruptDeviceID, u32 interruptID);
void DemoInitialize();
void DemoRun();
void DemoCleanup();
void EnableCaches();
void DisableCaches();
void SD_Init();
void SD_Log(int time, float temp, float hum, float press, float alt, int storm, char* lat, char* lon);


float GetStandardPressure(float alt_m) {
    float base = 1.0 - (0.0000225577 * alt_m);
    return 1013.25 * pow(base, 5.25588);
}


int main() {
   DemoInitialize();
   DemoRun();
   DemoCleanup();
   return 0;
}


void DemoInitialize() {
   EnableCaches();

   xil_printf("Initializing System...\n\r");


   XGpio_Initialize(&btnGpio, BUTTON_DEVICE_ID);
   XGpio_SetDataDirection(&btnGpio, 1, 0xFF);

   XGpio_Initialize(&swGpio, SWITCH_DEVICE_ID);
   XGpio_SetDataDirection(&swGpio, 1, 0xFF);

   XGpio_Initialize(&ledGpio, LED_DEVICE_ID);
   XGpio_SetDataDirection(&ledGpio, LED_CHANNEL, 0x00);


   OLED_Begin(&myOled, XPAR_PMODOLED_0_AXI_LITE_GPIO_BASEADDR, XPAR_PMODOLED_0_AXI_LITE_SPI_BASEADDR, orientation, invert);
   HYGRO_begin(&myHygro, XPAR_PMODHYGRO_0_AXI_LITE_IIC_BASEADDR, 0x40, XPAR_PMODHYGRO_0_AXI_LITE_TMR_BASEADDR, XPAR_PMODHYGRO_0_DEVICE_ID, TIMER_FREQ_HZ);
   NAV_begin(&myNav, XPAR_PMODNAV_0_AXI_LITE_GPIO_BASEADDR, XPAR_PMODNAV_0_AXI_LITE_SPI_BASEADDR);
   NAV_Init(&myNav);

   GPS_begin(&GPS, XPAR_PMODGPS_0_AXI_LITE_GPIO_BASEADDR, XPAR_PMODGPS_0_AXI_LITE_UART_BASEADDR, PERIPHERAL_CLK);
   #ifdef __MICROBLAZE__
      SetupInterruptSystem(&GPS, XPAR_INTC_0_DEVICE_ID, XPAR_INTC_0_PMODGPS_0_VEC_ID);
   #else
      SetupInterruptSystem(&GPS, XPAR_PS7_SCUGIC_0_DEVICE_ID, XPAR_FABRIC_PMODGPS_0_GPS_UART_INTERRUPT_INTR);
   #endif
   GPS_setUpdateRate(&GPS, 1000);


   SD_Init();

   xil_printf("Initialization Complete.\n\r");
}


void SD_Init() {
    FRESULT Res;
    TCHAR *Path = "0:/";
    UINT bytes_written;

    Res = f_mount(&FatFs, Path, 1);

    if (Res != FR_OK) {
        xil_printf("SD Mount Failed! Error: %d\r\n", Res);
        sd_mounted = 0;
    } else {
        xil_printf("SD Card Mounted.\r\n");
        sd_mounted = 1;

        Res = f_open(&Fil, "log.csv", FA_WRITE | FA_OPEN_ALWAYS);
        if (Res == FR_OK) {
            f_lseek(&Fil, f_size(&Fil));
            char header[] = "Time_s,Temp_F,Hum_%,Press_hPa,Alt_ft,Storm,Lat,Lon\n";
            f_write(&Fil, header, strlen(header), &bytes_written);
            f_close(&Fil);
        }
    }
}

void SD_Log(int time, float temp, float hum, float press, float alt, int storm, char* lat, char* lon) {
    if(!sd_mounted) return;

    FRESULT Res;
    UINT bytes_written;
    char buffer[128];

    Res = f_open(&Fil, "log.csv", FA_WRITE | FA_OPEN_ALWAYS);
    if (Res == FR_OK) {
        f_lseek(&Fil, f_size(&Fil));
        sprintf(buffer, "%d,%.2f,%.2f,%.2f,%.2f,%d,%s,%s\n",
                 time, temp, hum, press, alt, storm, lat, lon);
        f_write(&Fil, buffer, strlen(buffer), &bytes_written);
        f_close(&Fil);
    }
}


void DemoRun() {
   float temp_c, temp_f, hum_per, press_hpa;
   float alt_m = 0.0, alt_ft = 0.0;
   float expected_pressure = 1013.25;
   float pressure_diff = 0.0;

   char *lat_str = "Wait";
   char *lon_str = "Wait";
   char *alt_str_gps = "0.0";

   int whole, thousandths;
   char displayBuf[32];


   int system_active = 0;
   int current_screen = 0;
   int btn_state = 0;
   int last_btn_state = 0;
   int sw_val = 0, sw0_stable = 0, sw1_storm = 0;

   int update_counter = 0;
   int blink_counter = 0;
   int led_bits = 0;
   int storm_flag = 0;

   int mission_time_sec = 0;

   OLED_ClearBuffer(&myOled);
    OLED_SetCursor(&myOled, 0, 0); OLED_PutString(&myOled, "Tracker for");
    OLED_SetCursor(&myOled, 0, 1);OLED_PutString(&myOled, "Weather/location");
    OLED_SetCursor(&myOled, 0, 2);OLED_PutString(&myOled, "please press");

    OLED_SetCursor(&myOled, 0, 3); OLED_PutString(&myOled, "BTN0 to Start");
    OLED_Update(&myOled);

   while (1) {

      btn_state = XGpio_DiscreteRead(&btnGpio, 1) & 0x01;
      sw_val = XGpio_DiscreteRead(&swGpio, 1);
      sw0_stable = (sw_val & 0x01);
      sw1_storm  = (sw_val & 0x02);

      if (btn_state && !last_btn_state) {
          if (system_active == 0) {
              system_active = 1;
              OLED_ClearBuffer(&myOled);
              OLED_SetCursor(&myOled, 0, 1); OLED_PutString(&myOled, "Starting...");
              OLED_Update(&myOled);
              sleep(1);
              update_counter = 10;
          } else {

              current_screen++;
              if(current_screen > 3) current_screen = 0;
              OLED_ClearBuffer(&myOled);
              update_counter = 10;
          }
      }
      last_btn_state = btn_state;


      led_bits = 0;
      if (GPS_isFixed(&GPS)) led_bits |= 0x01;
      else if ((blink_counter / 5) % 2 == 0) led_bits |= 0x01;

      if (storm_flag == 2) { if (blink_counter % 2 == 0) led_bits |= 0x08; }
      else { led_bits |= 0x08; }
      XGpio_DiscreteWrite(&ledGpio, LED_CHANNEL, led_bits);


      if (GPS.ping) {
          GPS_formatSentence(&GPS);
          if (GPS_isFixed(&GPS)) {
              lat_str = GPS_getLatitude(&GPS);
              lon_str = GPS_getLongitude(&GPS);
              alt_str_gps = GPS_getAltitudeString(&GPS);
              alt_m = atof(alt_str_gps);
              alt_ft = alt_m * 3.28084;
          }
          GPS.ping = FALSE;
      }


      if (system_active && update_counter >= 10) {
          update_counter = 0;
          mission_time_sec++;


          temp_c = HYGRO_getTemperature(&myHygro);
          temp_f = HYGRO_tempC2F(temp_c);
          hum_per = HYGRO_getHumidity(&myHygro);
          NAV_ReadPressurehPa(&myNav);
          press_hpa = myNav.hPa;
          expected_pressure = GetStandardPressure(alt_m);


          if (sw1_storm) press_hpa = expected_pressure - 15.0;
          else if (sw0_stable) press_hpa = expected_pressure;

          pressure_diff = press_hpa - expected_pressure;

          if (pressure_diff < -5.0) storm_flag = 2;
          else if (pressure_diff > 3.0) storm_flag = 1;
          else storm_flag = 0;


          SD_Log(mission_time_sec, temp_f, hum_per, press_hpa, alt_ft, storm_flag, lat_str, lon_str);


          OLED_ClearBuffer(&myOled);
          if(sw0_stable || sw1_storm) { OLED_SetCursor(&myOled, 15, 0); OLED_PutChar(&myOled, 'D'); }

          if (current_screen == 0) {
              whole = (int)temp_f; thousandths = (int)((temp_f - whole) * 1000); if(thousandths<0) thousandths*=-1;
              sprintf(displayBuf, "T: %d.%01d F", whole, thousandths/100);
              OLED_SetCursor(&myOled, 0, 0); OLED_PutString(&myOled, displayBuf);

              whole = (int)hum_per; thousandths = (int)((hum_per - whole) * 1000); if(thousandths<0) thousandths*=-1;
              sprintf(displayBuf, "H: %d.%01d %%", whole, thousandths/100);
              OLED_SetCursor(&myOled, 0, 1); OLED_PutString(&myOled, displayBuf);

              whole = (int)press_hpa; thousandths = (int)((press_hpa - whole) * 1000); if(thousandths<0) thousandths*=-1;
              sprintf(displayBuf, "P: %d hPa", whole);
              OLED_SetCursor(&myOled, 0, 2); OLED_PutString(&myOled, displayBuf);

              whole = (int)alt_ft; sprintf(displayBuf, "A: %d ft", whole);
              OLED_SetCursor(&myOled, 0, 3); OLED_PutString(&myOled, displayBuf);
          }
          else if (current_screen == 1) {
             OLED_SetCursor(&myOled, 0, 0); OLED_PutString(&myOled, "- GPS STATUS -");
             OLED_SetCursor(&myOled, 0, 1);
             if (GPS_isFixed(&GPS)) OLED_PutString(&myOled, "Status: Locked"); else OLED_PutString(&myOled, "Status: Search");
             sprintf(displayBuf, "Lat:%s", lat_str);
             OLED_SetCursor(&myOled, 0, 2); OLED_PutString(&myOled, displayBuf);
             sprintf(displayBuf, "Lon:%s", lon_str);
             OLED_SetCursor(&myOled, 0, 3); OLED_PutString(&myOled, displayBuf);
          }
          else if (current_screen == 2) {
             OLED_SetCursor(&myOled, 0, 0); OLED_PutString(&myOled, "- STORM STATUS -");
             OLED_SetCursor(&myOled, 0, 1);
             if (storm_flag == 2) OLED_PutString(&myOled, "!! STORM !!");
             else if (storm_flag == 1) OLED_PutString(&myOled, "High Pressure");
             else OLED_PutString(&myOled, "Stable");


             whole = (int)expected_pressure; sprintf(displayBuf, "Exp: %d hPa", whole);
             OLED_SetCursor(&myOled, 0, 2); OLED_PutString(&myOled, displayBuf);

             whole = (int)pressure_diff; thousandths = (int)((pressure_diff - whole) * 100); if(thousandths<0) thousandths*=-1;
             sprintf(displayBuf, "Diff: %d.%02d hPa", whole, thousandths);
             OLED_SetCursor(&myOled, 0, 3); OLED_PutString(&myOled, displayBuf);
          }
          else if (current_screen == 3) { // NEW SD CARD SCREEN
             OLED_SetCursor(&myOled, 0, 0); OLED_PutString(&myOled, "-SD CARD STATUS-");

             OLED_SetCursor(&myOled, 0, 1);
             if(sd_mounted) OLED_PutString(&myOled, "SD: MOUNTED");
             else           OLED_PutString(&myOled, "SD: NOT READABLE");

             sprintf(displayBuf, "Time: %d s", mission_time_sec);
             OLED_SetCursor(&myOled, 0, 2); OLED_PutString(&myOled, displayBuf);

             OLED_SetCursor(&myOled, 0, 3); OLED_PutString(&myOled, "Writing to CSV");
          }

          OLED_Update(&myOled);


          printf("DATA,%.2f,%.2f,%.2f,%.2f,%d,%s,%s\n",
                  temp_f, hum_per, press_hpa, alt_ft,
                  storm_flag, lat_str, lon_str);
      }
      update_counter++;
      blink_counter++;
      usleep(100000);
   }
}


int SetupInterruptSystem(PmodGPS *InstancePtr, u32 interruptDeviceID, u32 interruptID) {
   int Result; u16 Options;
#ifdef XPAR_XINTC_NUM_INSTANCES
   INTC *IntcInstancePtr = &intc;
   Result = XIntc_Initialize(IntcInstancePtr, interruptDeviceID);
   if (Result != XST_SUCCESS) return Result;
   XIntc_Connect(IntcInstancePtr, interruptID, (Xil_ExceptionHandler) XUartNs550_InterruptHandler, &InstancePtr->GPSUart);
   XIntc_Enable(IntcInstancePtr, interruptID);
   Result = XIntc_Start(IntcInstancePtr, XIN_REAL_MODE);
   if (Result != XST_SUCCESS) return Result;
   XUartNs550_SetHandler(&InstancePtr->GPSUart, (void*)GPS_intHandler, InstancePtr);
   Xil_ExceptionInit();
   Xil_ExceptionRegisterHandler(XIL_EXCEPTION_ID_INT, (Xil_ExceptionHandler)INTC_HANDLER, IntcInstancePtr);
   Xil_ExceptionEnable();
   Options = XUN_OPTION_DATA_INTR | XUN_OPTION_FIFOS_ENABLE;
   XUartNs550_SetOptions(&InstancePtr->GPSUart, Options);
#endif
#ifdef XPAR_SCUGIC_0_DEVICE_ID
   INTC *IntcInstancePtr = &intc;
   XScuGic_Config *IntcConfig;
   IntcConfig = XScuGic_LookupConfig(interruptDeviceID);
   if (NULL == IntcConfig) return XST_FAILURE;
   Result = XScuGic_CfgInitialize(IntcInstancePtr, IntcConfig, IntcConfig->CpuBaseAddress);
   if (Result != XST_SUCCESS) return XST_FAILURE;
   XScuGic_SetPriorityTriggerType(IntcInstancePtr, interruptID, 0xA0, 0x3);
   Result = XScuGic_Connect(IntcInstancePtr, interruptID, (Xil_ExceptionHandler) XUartNs550_InterruptHandler, &InstancePtr->GPSUart);
   if (Result != XST_SUCCESS) return Result;
   XScuGic_Enable(IntcInstancePtr, interruptID);
   XUartNs550_SetHandler(&InstancePtr->GPSUart, (void*) GPS_intHandler, InstancePtr);
   Xil_ExceptionInit();
   Xil_ExceptionRegisterHandler(XIL_EXCEPTION_ID_INT, (Xil_ExceptionHandler) INTC_HANDLER, IntcInstancePtr);
   Xil_ExceptionEnable();
   Options = XUN_OPTION_DATA_INTR | XUN_OPTION_FIFOS_ENABLE;
   XUartNs550_SetOptions(&InstancePtr->GPSUart, Options);
#endif
   return XST_SUCCESS;
}

void DemoCleanup() { OLED_End(&myOled); DisableCaches(); }
void EnableCaches() {
#ifdef __MICROBLAZE__
#ifdef XPAR_MICROBLAZE_USE_ICACHE
   Xil_ICacheEnable();
#endif
#ifdef XPAR_MICROBLAZE_USE_DCACHE
   Xil_DCacheEnable();
#endif
#endif
}
void DisableCaches() {
#ifdef __MICROBLAZE__
#ifdef XPAR_MICROBLAZE_USE_DCACHE
   Xil_DCacheDisable();
#endif
#ifdef XPAR_MICROBLAZE_USE_ICACHE
   Xil_ICacheDisable();
#endif
#endif
}
