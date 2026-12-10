#pragma once
#define BMI2_OK 0
#define BMI2_ACCEL 1
#define BMI2_GYRO 2
#define BMI2_ACC_ODR_200HZ 0
#define BMI2_ACC_RANGE_2G 0
#define BMI2_ACC_NORMAL_AVG4 0
#define BMI2_PERF_OPT_MODE 0
#define BMI2_GYR_ODR_200HZ 0
#define BMI2_GYR_RANGE_250 0
#define BMI2_GYR_NORMAL_MODE 0
#define BMI2_GYR_OIS_250 0
struct bmi2_sens_config {
 int type;
 struct {struct {int odr,range,bwp,filter_perf;} acc;struct {int odr,range,bwp,filter_perf,noise_perf,ois_range;} gyr;} cfg;
};
struct BMI270 {int beginI2C(int,WireMock&){return 0;}int disableAdvancedPowerSave(){return 0;}int setConfigs(bmi2_sens_config*,int){return 0;}};
