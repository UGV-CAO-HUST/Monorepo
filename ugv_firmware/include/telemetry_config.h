#pragma once
#ifndef IMU_ACQUISITION_HZ
#define IMU_ACQUISITION_HZ 200U
#endif
#ifndef IMU_PUBLISH_HZ
#define IMU_PUBLISH_HZ 50U
#endif
#ifndef UGV_ROS_DOMAIN_ID
#define UGV_ROS_DOMAIN_ID 0
#endif
#if !IMU_PUBLISH_HZ || !IMU_ACQUISITION_HZ || IMU_PUBLISH_HZ > IMU_ACQUISITION_HZ || IMU_ACQUISITION_HZ > 200
#error "Choose positive integer rates with publish <= acquisition <= sensor ODR (200 Hz)."
#elif 1000 % IMU_PUBLISH_HZ || 1000 % IMU_ACQUISITION_HZ
#error "Choose rates that divide the 1 kHz scheduler tick."
#endif
