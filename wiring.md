# Sơ đồ kết nối UGV MCU ↔ BMI088 IMU

**Vi điều khiển:** STM32H750VBT6 (ARM Cortex-M7)

**Giao thức:** SPI1, truyền dữ liệu 8-bit, MSB-first, SPI Mode 0 (CPOL = 0, CPHA = 0). Hai tín hiệu Chip Select (CS) được điều khiển bằng GPIO độc lập.

Cấu hình chân IMU nằm trong `UGV MCU/src/imu.c`. Cấu hình chân PWM nằm trong `UGV MCU/src/actuator_control.c`.

## Ngõ ra PWM điều khiển UGV

TIM4 tạo hai tín hiệu PWM độc lập, chu kỳ 20 ms (50 Hz), với độ rộng xung tính bằng microsecond. `actuator_init()` khởi tạo servo ở 1400 µs và ESC ở 1500 µs, tương ứng với vị trí giữa và lệnh trung tính.

| Chân STM32H750VBT6 | Tín hiệu MCU | Chức năng / Ghi chú |
|---|---|---|
| PB6 (TIM4_CH1, AF2) | STEERING_PWM | PWM điều khiển servo lái |
| PB7 (TIM4_CH2, AF2) | ESC_PWM | PWM điều khiển ESC |

Gọi `actuator_teleop(esc_pwm_us, servo_angle_deg)` từ task FreeRTOS. Lệnh nhận xung ESC từ 1000 đến 2000 µs và góc lái theo độ nguyên có dấu. Task actuator tự xử lý đổi chiều ESC và đưa cả hai đầu ra về trung tính khi lệnh hết hạn sau 500 ms. Cần cấp nguồn phù hợp cho servo/ESC và nối chung GND với MCU.

## Bảng kết nối phần cứng

| Chân STM32H750VBT6 | Tín hiệu MCU | Chân BMI088 | Chức năng / Ghi chú |
|---|---|---|---|
| PA5 (SPI1 SCK, AF5) | SCK | Pin 8 – SCK | Xung clock SPI dùng chung |
| PA7 (SPI1 MOSI, AF5) | MOSI | Pin 9 – SDI | Truyền dữ liệu từ MCU đến cảm biến |
| PA6 (SPI1 MISO, AF5) | MISO | Pin 15 – SDO1 và Pin 10 – SDO2 | Nối chung hai chân dữ liệu đầu ra vào MISO; chỉ được kích hoạt một CS tại mỗi thời điểm |
| PB0 (GPIO Output) | ACC_CS | Pin 14 – CSB1 | Chip Select của accelerometer, tích cực mức thấp |
| PB1 (GPIO Output) | GYR_CS | Pin 5 – CSB2 | Chip Select của gyroscope, tích cực mức thấp |
| 3V3 | VCC | Pin 3 – VDD | Cấp nguồn 3,3 V ổn định |
| 3V3 | VDDIO | Pin 11 – VDDIO | Cấp nguồn logic 3,3 V, cùng mức điện áp với MCU |
| GND chung | GND | Pin 4 – GNDA và Pin 6 – GNDIO | Nối về GND chung của hệ thống |
| GND chung | PS | Pin 7 – PS | Kéo xuống GND để chọn giao tiếp SPI cho gyroscope |
| GND chung | NC | Pin 2 – NC | Nối GND theo sơ đồ kết nối SPI tham chiếu của Bosch |

**Lưu ý:**
- Nguồn VCC sử dụng **3V3 (3,3 V)**, không cấp trực tiếp 5 V.
- Tất cả chân GND phải được nối về **GND chung (Common Ground)** giữa STM32 và BMI088.
- Hai khối accelerometer và gyroscope sử dụng chung bus SPI nhưng có chân CS độc lập.

**Tài liệu tham khảo:** [Bosch BMI088 Datasheet](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmi088-ds001.pdf)
