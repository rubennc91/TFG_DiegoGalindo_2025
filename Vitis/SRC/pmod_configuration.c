/******************************************************************************
*
* Copyright (C) 2009 - 2014 Xilinx, Inc.  All rights reserved.
*
* Permission is hereby granted, free of charge, to any person obtaining a copy
* of this software and associated documentation files (the "Software"), to deal
* in the Software without restriction, including without limitation the rights
* to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
* copies of the Software, and to permit persons to whom the Software is
* furnished to do so, subject to the following conditions:
*
* The above copyright notice and this permission notice shall be included in
* all copies or substantial portions of the Software.
*
* Use of the Software is limited solely to applications:
* (a) running on a Xilinx device, or
* (b) that interact with a Xilinx device through a bus or interconnect.
*
* THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
* IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
* FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
* XILINX  BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY,
* WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF
* OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
* SOFTWARE.
*
* Except as contained in this notice, the name of the Xilinx shall not be used
* in advertising or otherwise to promote the sale, use or other dealings in
* this Software without prior written authorization from Xilinx.
*
******************************************************************************/

/*
 * pmod_config.c:
 *
 * This application configures UART 16550 to baud rate 9600.
 * PS7 UART (Zynq) is not initialized by this application, since
 * bootrom/bsp configures it to baud rate 115200
 *
 * ------------------------------------------------
 * | UART TYPE   BAUD RATE                        |
 * ------------------------------------------------
 *   uartns550   9600
 *   uartlite    Configurable only in HW design
 *   ps7_uart    115200 (configured by bootrom/bsp)
 */

#include <stdio.h>
#include "math.h"
#include "PmodNAV.h"
#include "sleep.h"
#include "xil_cache.h"
#include "xparameters.h"
#include "xtime_l.h"
#include "xil_io.h"
#include "madgwick_f2.h"
#include "imu_filter.h"

#define Rad (M_PI / 180.0f)

// === Calibración aplicada ===

//IMU 0
// Acelerómetro (G)
#define ACCEL_X_OFFSET -0.072912f
#define ACCEL_Y_OFFSET -0.026571f
#define ACCEL_Z_OFFSET 0.986833f
// Giroscopio (°/s)
#define GYRO_X_OFFSET 0.092840f
#define GYRO_Y_OFFSET 0.202737f
#define GYRO_Z_OFFSET  0.874873f
// Magnetómetro (Gauss)
#define MAG_X_OFFSET 0.066798f
#define MAG_Y_OFFSET 0.406468f
#define MAG_Z_OFFSET -0.173880f

//IMU 1
// Acelerómetro (G)
#define ACCEL_X_OFFSET_1 -0.003708f
#define ACCEL_Y_OFFSET_1 -0.102963f
#define ACCEL_Z_OFFSET_1 0.972308f
// Giroscopio (°/s)
#define GYRO_X_OFFSET_1  1.869117f
#define GYRO_Y_OFFSET_1  0.891082f
#define GYRO_Z_OFFSET_1  -0.155489f
// Magnetómetro (Gauss)
#define MAG_X_OFFSET_1   -0.040028f
#define MAG_Y_OFFSET_1   0.495862f
#define MAG_Z_OFFSET_1   -0.178348f


/*************************** Global Variables ******************************/

PmodNAV nav;
PmodNAV nav1;

static MadgwickFilt filter0;
static MadgwickFilt filter1;

/********************* Function Forward Declarations ***********************/

void NavDemo_Initialize(void);
void NavDemo_Run(void);
void NavDemo_Cleanup(void);

float NavDemo_ComputePref(float hPa, float altitudeMeters);
float NavDemo_ConvPresToAltF(float Pref, float hPa);
float NavDemo_ConvPresToAltM(float Pref, float hPa);

float NavDemo_ConvTempCToTempF(float tempC);
float NavDemo_ConvFeetToMeters(float feet);
float NavDemo_ConvMetersToFeet(float meters);

float NavDemo_AngleInXY(NAV_RectCoord r);
float NavDemo_DegreesFromVertical(NAV_RectCoord r);
float NavDemo_ScalarProjection(NAV_RectCoord orient, NAV_RectCoord r);

void NavDemo_EnableCaches(void);
void NavDemo_DisableCaches(void);

/***************************** Function Definitions ************************/

int main(void) {

   NavDemo_Initialize();
   NavDemo_Run();
   NavDemo_Cleanup();

   return 0;
}


void NavDemo_Initialize(void) {

    NavDemo_EnableCaches();
    //xil_printf("Inicializando PmodNAV...\n\r");
    //Nav_0
    NAV_begin ( // intialize the PmodNAV driver device
        &nav,
        XPAR_PMODNAV_0_AXI_LITE_GPIO_BASEADDR,
        XPAR_PMODNAV_0_AXI_LITE_SPI_BASEADDR
		);

    //Nav_1
   NAV_begin ( // intialize the PmodNAV driver device
        &nav1,
		XPAR_PMODNAV_1_AXI_LITE_GPIO_BASEADDR,
		XPAR_PMODNAV_1_AXI_LITE_SPI_BASEADDR
    );

    // initialize the connection with each spi slave
    NAV_Init(&nav);

	int i, j;
	int16_t magMin[3] = {0, 0, 0};
	int16_t magMax[3] = {0, 0, 0}; // The road warrior
	int16_t mBiasRaw[3];
	for (i=0; i<128; i++)
	{
		s16 MagX, MagY, MagZ;
		NAV_ReadMag(&nav, &MagX, &MagY, &MagZ);
		int16_t magTemp[3] = {0, 0, 0};
		magTemp[0] = MagX;
		magTemp[1] = MagY;
		magTemp[2] = MagZ;
		for (j = 0; j < 3; j++)
		{
			if (magTemp[j] > magMax[j]) magMax[j] = magTemp[j];
			if (magTemp[j] < magMin[j]) magMin[j] = magTemp[j];
		}
		usleep(100000); // 10 Hz
	}
	for (j = 0; j < 3; j++)
	{
		mBiasRaw[j] = (magMax[j] + magMin[j]) / 2;
		// mBias[j] = calcMag(mBiasRaw[j]);

		uint8_t msb, lsb;
		msb = (mBiasRaw[j] & 0xFF00) >> 8;
		lsb = mBiasRaw[j] & 0x00FF;
		NAV_WriteSPI(&nav, NAV_INST_MAG, NAV_MAG_OFFSET_X_REG_L_M + (2 * j), lsb);
		NAV_WriteSPI(&nav, NAV_INST_MAG, NAV_MAG_OFFSET_X_REG_H_M + (2 * j), msb);
	}






    NAV_Init(&nav1);


//       	magMin[3] = {0, 0, 0};
//    	magMax[3] = {0, 0, 0}; // The road warrior
//    	mBiasRaw[3];
    	for (i=0; i<128; i++)
    	{
    		s16 MagX, MagY, MagZ;
    		NAV_ReadMag(&nav1, &MagX, &MagY, &MagZ);
    		int16_t magTemp[3] = {0, 0, 0};
    		magTemp[0] = MagX;
    		magTemp[1] = MagY;
    		magTemp[2] = MagZ;
    		for (j = 0; j < 3; j++)
    		{
    			if (magTemp[j] > magMax[j]) magMax[j] = magTemp[j];
    			if (magTemp[j] < magMin[j]) magMin[j] = magTemp[j];
    		}
    		usleep(100000); // 10 Hz
    	}
    	for (j = 0; j < 3; j++)
    	{
    		mBiasRaw[j] = (magMax[j] + magMin[j]) / 2;
    		// mBias[j] = calcMag(mBiasRaw[j]);

    		uint8_t msb, lsb;
    		msb = (mBiasRaw[j] & 0xFF00) >> 8;
    		lsb = mBiasRaw[j] & 0x00FF;
    		NAV_WriteSPI(&nav1, NAV_INST_MAG, NAV_MAG_OFFSET_X_REG_L_M + (2 * j), lsb);
    		NAV_WriteSPI(&nav1, NAV_INST_MAG, NAV_MAG_OFFSET_X_REG_H_M + (2 * j), msb);
    	}

    //Inicializar los filtros Madgwick para cada sensor
    // Madgwick_INIT(&filter0);
    filter0.q0 = -1.0f;
    filter0.q1 = 0.0f;
    filter0.q2 = 0.0f;
    filter0.q3 = 0.2f;
	// Madgwick_INIT(&filter1);
    filter1.q0 = -1.0f;
    filter1.q1 = 0.0f;
    filter1.q2 = 0.0f;
    filter1.q3 = 0.2f;

    //xil_printf("PmodNAV listo.\n\r");
}

void NavDemo_Run(void) {
//   XTime tStart, tEnd;

   // =========== SENSOR 0 ===========

   //Variables filtro Madgwick
   float gx, gy, gz, ax, ay, az, mx, my, mz;
    // Filtros de media + zona muerta
    IMU_3AxisFilter gyroFilt0;
    IMU_3AxisFilter accelFilt0;
    IMU_3AxisFilter magFilt0;

   // =========== SENSOR 1 ===========

   //float gx1, gy1, gz1, ax1, ay1, az1, mx1, my1, mz1;
    // Filtros de media + zona muerta
    IMU_3AxisFilter gyroFilt1;
    IMU_3AxisFilter accelFilt1;
    IMU_3AxisFilter magFilt1;

    // Inicializar los filtros

    // =========== SENSOR 0 ===========
    //IMU_3AxisFilter_Init(&gyroFilt0, GYRO_DEADZONE_RAD);
    //IMU_3AxisFilter_Init(&accelFilt0, ACCEL_DEADZONE_G);
    //IMU_3AxisFilter_Init(&magFilt0, MAG_DEADZONE_GAUSS);

    // =========== SENSOR 1 ===========
    //IMU_3AxisFilter_Init(&gyroFilt1, GYRO_DEADZONE_RAD);
    //IMU_3AxisFilter_Init(&accelFilt1, ACCEL_DEADZONE_G);
    //IMU_3AxisFilter_Init(&magFilt1, MAG_DEADZONE_GAUSS);

   //printf("Pmod Nav Demo Started\n\r");

   while(1){

	  //NAV_GetDeviceID(&nav);
//	  XTime_GetTime(&tStart);


	  // =========== SENSOR 0 ===========
	  NAV_GetData(&nav);
	  NAV_GetData(&nav1);

	  // Gyroscopio (en rad/s)
//	  gx = -(nav.gyroData.X) * Rad;
//	  gy = -(nav.gyroData.Y) * Rad;
//	  gz = -(nav.gyroData.Z) * Rad;
//
//	  // Acelerómetro (G)
//	  ax = -nav.acclData.X;
//	  ay = -nav.acclData.Y;
//	  az = -nav.acclData.Z;
//
//	  // Magnetómetro (Gauss)
//	  mx =  nav.magData.X;
//	  my =  -nav.magData.Y;
//	  mz =  -nav.magData.Z;


      //printf("%.4f %.4f %.4f %.4f %.4f %.4f %.4f %.4f %.4f\n\r", ax, ay, az, gx, gy, gz, mx*80, my*80, mz*80);

	  //Llama al imu_filter
      //IMU_3AxisFilter_Update(&gyroFilt0, &gx, &gy, &gz);
      //IMU_3AxisFilter_Update(&accelFilt0, &ax, &ay, &az);
      // IMU_3AxisFilter_Update(&magFilt0, &mx, &my, &mz);

      // Llamada al filtro Madgwick
//	  MadgwickAHRSupdate(&filter0, gx, gy, gz, ax, ay, az, mx, my, mz);
	  MadgwickAHRSupdate(&filter0,
			  -(nav.gyroData.X) * Rad,
			  -(nav.gyroData.Y) * Rad,
			  -(nav.gyroData.Z) * Rad,
			  -nav.acclData.X,
			  -nav.acclData.Y,
			  -nav.acclData.Z,
			  nav.magData.X,
			  -nav.magData.Y,
			  -nav.magData.Z);

      //Filto Madwick
      //printf("=== FILTRO MADGWICK ===\n\r");
//	  printf("%.4f, %.4f, %.4f, %.4f, ", filter0.q0, filter0.q1, filter0.q2, filter0.q3);
      //printf("\n\r");
	  // =========== SENSOR 1 ===========
//	  NAV_GetData(&nav1);

//	  // Gyroscopio (G)
//	  gx = -(nav1.gyroData.X) * Rad;
//	  gy = -(nav1.gyroData.Y) * Rad;
//	  gz = -(nav1.gyroData.Z) * Rad;
//
//	  // Acelerómetro (A)
//	  ax = -nav1.acclData.X;
//	  ay = -nav1.acclData.Y;
//	  az = -nav1.acclData.Z;
//
//	  // Magnetómetro (Gauss)
//	  mx =  nav1.magData.X;
//	  my =  -nav1.magData.Y;
//	  mz =  -nav1.magData.Z;


	  //printf("%.4f %.4f %.4f %.4f %.4f %.4f %.4f %.4f %.4f\n\r", ax, ay, az, gx, gy, gz, mx, my, mz);

	  //Llama al imu_filter
      //IMU_3AxisFilter_Update(&gyroFilt1, &gx, &gy, &gz);
      //IMU_3AxisFilter_Update(&accelFilt1, &ax, &ay, &az);
      //IMU_3AxisFilter_Update(&magFilt1, &mx, &my, &mz);

      // Llamada al filtro Madgwick
//	  MadgwickAHRSupdate(&filter1, gx, gy, gz, ax, ay, az, mx, my, mz);
	  MadgwickAHRSupdate(&filter1,
			  -(nav1.gyroData.X) * Rad,
			  -(nav1.gyroData.Y) * Rad,
			  -(nav1.gyroData.Z) * Rad,
			  -nav1.acclData.X,
			  -nav1.acclData.Y,
			  -nav1.acclData.Z,
			  nav1.magData.X,
			  -nav1.magData.Y,
			  -nav1.magData.Z);

      //Filto Madwick
      //printf("=== FILTRO MADGWICK ===\n\r");
	  printf("%.4f, %.4f, %.4f, %.4f, %.4f, %.4f, %.4f, %.4f\n\r", filter0.q0, filter0.q1, filter0.q2, filter0.q3, filter1.q0, filter1.q1, filter1.q2, filter1.q3);
//      printf("%.4f, %.4f, %.4f, %.4f\n\r", filter1.q0, filter1.q1, filter1.q2, filter1.q3);
      //usleep(90000);
//      XTime_GetTime(&tEnd);
//      // Medir tiempo en ciclos y microsegundos (suponiendo 333 MHz)
//      u64 cycles = tEnd - tStart;
//      float time_us = (float)cycles / 333.0;
//      int time_us_scaled = (int)(time_us * 100);
//
//      //printf("Tiempo del filtro: %llu ciclos\n\r", cycles);
//      printf(" %d.%02dus\n\r",time_us_scaled / 100, time_us_scaled % 100);
      //printf("\n\r");
    }

}

/*** void NavDemo_Cleanup(void)
**
**   Parameters:
**      None
**
**   Return Values:
**      None
**
**   Errors:
**      None
**
**   Description:
**      This function closes the PmodNAV device and ends the demo
*/
void NavDemo_Cleanup(void) {
   NAV_end(&nav);
   //NAV_end(&nav1);
   NavDemo_DisableCaches();
}

/*** float NavDemo_ComputePref(float hPa, float altitudeMeters)
**
**   Parameters:
**      hPa            - a reading of the current pressure
**      altitudeMeters - the parameter used to calibrate the altitude computing,
**                       is considered known for the wanted location
**
**   Return Values:
**      Pref - the reference pressure in hPa
**
**   Errors:
**      None
**
**   Description:
**      This function provides the reference pressure computed with a known
**      altitude for the given location it performs a pressure reading, then
**      computes the reference pressure using the altitude parameter.
**
**      It needs to be called once for the correct operation of the altitude
**      function, all the following pressure readings are affected by it. This
**      This is needed because the current altitude is also affected by the
**      current sea level air pressure, while the barometric pressure formula
**      used to compute altitude is considering the sea level pressure constant
**      at all times.
*/
float NavDemo_ComputePref(float hPa, float altitudeMeters) {
   float altitudeFeet = NavDemo_ConvMetersToFeet(altitudeMeters);
   float temp = 1 - (altitudeFeet / 145366.45);
   temp = hPa / (powf(temp, 1.0 / 0.190284));
   return temp;
}

/*** float NavDemo_ConvPresToAltM(float hPa)
**
**   Parameters:
**      float hPa - parameter representing the value of pressure in hPa
**
**   Return Values:
**      float altMeters - it returns the current altitude based on the measured
**                        pressure and the previously computed reference
**                        pressure
**
**   Errors:
**      None
**
**   Description:
**      This function calls the ConvPresToAltF function to obtain the altitude
**      in feet. Then it converts it to meters.
**      The Pref is computed once and used for further calculations of the
**      altitude.
*/
float NavDemo_ConvPresToAltM(float Pref, float hPa) {
   return NavDemo_ConvPresToAltF(Pref, hPa) * 0.3048;
}

/*** float NavDemo_ConvPresToAltF(float Pref, float hPa)
**
**   Parameters:
**      float Pref - pressure reference
**      float hPa  - parameter representing the value of pressure in hPa
**
**   Return Values:
**      float altFeet - returns the value of the altitude in feet
**
**   Errors:
**      None
**
**   Description:
**      This function converts the provided pressure to altitude (in feet) using
**      the previously computed Pref as reference pressure.
**
**      The calculation of altitude is based on the following formula:
**      Altitude_ft = (1-pow(*Pressure_mb/1013.25,0.190284))*145366.45
*/
float NavDemo_ConvPresToAltF(float Pref, float hPa) {
   return ((1 - pow(hPa / Pref, 0.190284)) * 145366.45);
}

/*** float NavDemo_ConvTempCToTempF(float tempC)
**
**   Parameters:
**      tempC - parameter representing the value of temperature expressed in
**              degrees Celsius
**
**   Return Values:
**      float - returns the value of the temperature in degrees Fahrenheit
**
**   Errors:
**      None
**
**   Description:
**      This function performs the conversion from Celsius to Fahrenheit degrees
**      and returns the value of temperature in F
**
*/
float NavDemo_ConvTempCToTempF(float tempC) {
   return 32 + (tempC * 1.8);
}

/*** float NavDemo_ConvFeetToMeters(float feet)
**
**   Parameters:
**      feet - a distance in feet
**
**   Return Values:
**      float - returns the parameter feet converted to meters
**
**   Errors:
**
**   Description:
**      This function performs the conversion from units of feet to meters
*/
float NavDemo_ConvFeetToMeters(float feet) {
   return feet * 0.3048;
}

/*** float NavDemo_ConvMetersToFeet(float meters)
**
**   Parameters:
**      meters - a distance in meters
**
**   Return Values:
**      float - returns the parameter meters converted to feet
**
**   Errors:
**
**   Description:
**      This function performs the conversion from units of meters to feet
*/
float NavDemo_ConvMetersToFeet(float meters) {
   return meters * 3.28084;
}

/*** float NavDemo_AngleInXY(NAV_RectCoord r)
**
**   Parameters:
**      r - the vector in rectangular coordinates to be converted to polar
**
**   Return Value:
**      p - returns the polar coordinate representation of the vector r
**          projected onto the XY plane
**
**   Errors:
**      None
**
**   Description:
**      The function computes the degrees the vector r is rotated about the
**      Z-axis from the vector (X=1,0,0)
*/
float NavDemo_AngleInXY(NAV_RectCoord r) {
   float d;
   if (r.X == 0)
      d = (r.Y < 0) ? 90 : 0;
   else
      d = atan2f(r.Y, r.X) * 180 / M_PI;
   if (d > 360)
      d -= 360;
   else if (d < 0)
      d += 360;
   return d;
}

/*** float NavDemo_DegreesFromVertical(NAV_RectCoord r)
**
**   Parameters:
**      r - the xyz vector to be operated upon
**
**   Return Value:
**      float - the angle in degrees between the vector r and the unit Z vector.
**
**   Errors:
**      None
**
**  Description:
**      The function computes the angle in degrees between the vector r and the
**      vector (0,0,Z=1)
*/
float NavDemo_DegreesFromVertical(NAV_RectCoord r) {
   // Determine the magnitude of the vector r.
   float rM = sqrtf(powf(r.X, 2) + powf(r.Y, 2) + powf(r.Z, 2));
   if (rM == 0)
      return 0.0;
   return acosf(r.Z / rM) * (180.0 / M_PI);
}

/*** float NavDemo_ScalarProjection(NAV_RectCoord orient, NAV_RectCoord r)
**
**   Parameters:
**      orient   - the xyz vector
**      rotation - the xyz vector
**
**   Return Value:
**      float - the angle in degrees between the vector r and the unit Z vector.
**
**   Errors:
**      None
**
**   Description:
**      This function returns the scalar projection of the r vector onto the
**      orient vector. This can be used with gyroscope and accelerometer data to
**      determine rotation of the PmodNAV about true vertical.
*/
float NavDemo_ScalarProjection(NAV_RectCoord orient, NAV_RectCoord r) {
   float oM = sqrtf(powf(orient.X, 2) + powf(orient.Y, 2) + powf(orient.Z, 2));
   return (r.X * orient.X + r.Y * orient.Y + r.Z * orient.Z) / oM;
}

/*** void NavDemo_EnableCaches(void)
**
**   Parameters:
**      None
**
**   Return Values:
**      None
**
**   Errors:
**      None
**
**   Description:
**      This function enables the instruction and/or data caches on
**      architectures that require them
*/
void NavDemo_EnableCaches(void) {
#ifdef __MICROBLAZE__
#ifdef XPAR_MICROBLAZE_USE_ICACHE
   Xil_ICacheEnable();
#endif
#ifdef XPAR_MICROBLAZE_USE_DCACHE
   Xil_DCacheEnable();
#endif
#endif
}

/*** void NavDemo_DisableCaches(void)
**
**   Parameters:
**      None
**
**   Return Values:
**      None
**
**   Errors:
**      None
**
**   Description:
**      This function disables the instruction and/or data caches on
**      architectures that require them
*/
void NavDemo_DisableCaches(void) {
#ifdef __MICROBLAZE__
#ifdef XPAR_MICROBLAZE_USE_ICACHE
   Xil_ICacheDisable();
#endif
#ifdef XPAR_MICROBLAZE_USE_DCACHE
   Xil_DCacheDisable();
#endif
#endif
}
