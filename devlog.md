# 16/11/2026

## Giao diện actuator FreeRTOS (phần firmware STM32)

- Cấu trúc lệnh dùng chung `ActuatorCommand` gồm `uint16_t esc_us` và `uint16_t steering_us`; nguồn được nhận diện bằng `CONTROL_ROS` hoặc `CONTROL_MCU`.
- `SubmitActuatorCommand()` chỉ nhận lệnh từ nguồn đang được chọn. Bộ đệm hàng đợi độ dài một giữ lệnh mới nhất; lệnh không hợp lệ tạo trạng thái an toàn và giá trị không hợp lệ không được áp dụng.
- `ActuatorTask` là nơi duy nhất cập nhật compare của TIM4 trong quá trình vận hành. Lệnh được kiểm tra mỗi 10 ms và hết hạn sau 500 ms không nhận lệnh mới.
- Khi khởi động, đổi nguồn, lệnh hết hạn hoặc giá trị sai, đầu ra an toàn là ESC 1500 µs và servo 1400 µs. API chọn nguồn `Actuator_SelectController()` khởi tạo trạng thái an toàn; mặc định sau reset là `CONTROL_MCU`.
- `Actuator_GetState()` trả về lệnh PWM đã áp dụng, nguồn điều khiển và mã trạng thái an toàn. Các giá trị này là lệnh PWM, **không phải vận tốc đo được**. Firmware chưa có encoder bánh xe; ước lượng vận tốc xe từ IMU/UWB/LiDAR sẽ được truyền như dữ liệu ước lượng riêng khi tích hợp tiếp.
- Các hàm kiểm tra `ServoInit()`, `ServoSweep()`, `ESC_setPWM()` và `MotorSweep()` gửi lệnh qua giao diện actuator, không ghi compare trực tiếp. Các hàm sweep và gửi lệnh MCU yêu cầu chọn `CONTROL_MCU` và gọi từ task FreeRTOS.
- Giao tiếp UART/ROS 2 và message ROS chưa được thêm trong giai đoạn này. Chúng sẽ gửi lệnh qua cùng `SubmitActuatorCommand()` khi được tích hợp.

## Servo lái UGV: khởi tạo PWM và ánh xạ góc Ackermann

### Cấu hình phần cứng

- Bộ định thời **TIM4** tạo hai kênh PWM độc lập trên STM32H750VBT6.
- **PB6 / TIM4_CH1 / AF2** là đầu ra điều khiển servo lái (`PWM_SERVO_CHANNEL`).
- **PB7 / TIM4_CH2 / AF2** là đầu ra điều khiển ESC (`PWM_ESC_CHANNEL`).
- Chu kỳ PWM là **20 ms**, tương ứng tần số **50 Hz**. Bộ đếm được đặt ở độ phân giải 1 µs; prescaler được tính theo clock APB1 hiện hành của MCU.
- Khi khởi tạo, servo lái bắt đầu ở xung trung tính **1400 µs**; ESC bắt đầu ở **1500 µs**.

### Dải PWM và hàm ánh xạ servo

Servo lái được hiệu chuẩn với ba điểm:

| Góc Ackermann | Độ rộng xung PWM |
|---:|---:|
| −22,85° (góc nhỏ nhất) | 1150 µs |
| 0° (trung tính) | 1400 µs |
| +22,85° (góc lớn nhất) | 1650 µs |

Dải xung được chấp nhận cho servo là **1150–1650 µs**. Hàm `Steering_AngleToPulseUs(float angle_deg)` trong `UGV MCU/src/servo.c` nhận góc Ackermann theo độ và trả về độ rộng xung microsecond dạng `uint16_t`; khai báo nằm trong `UGV MCU/include/servo.h`. Góc nhỏ hơn −22,85° được giới hạn về 1150 µs, góc lớn hơn +22,85° được giới hạn về 1650 µs. Giá trị 0° luôn trả về đúng 1400 µs.

Hàm dùng **nội suy tuyến tính từng đoạn (piecewise linear interpolation)** qua điểm trung tính. Đoạn âm nội suy từ (−22,85°, 1150 µs) đến (0°, 1400 µs); đoạn dương nội suy từ (0°, 1400 µs) đến (+22,85°, 1650 µs). Kết quả được làm tròn đến microsecond gần nhất. Cách này giữ chính xác điểm trung tính đã hiệu chuẩn và ánh xạ tuyến tính riêng mỗi bên; không giả định xung servo đối xứng quanh một trung tính khác.

Để cập nhật đầu ra, dùng `PWM_SetPulseUs(PWM_SERVO_CHANNEL, Steering_AngleToPulseUs(angle_deg))`. API PWM tổng quát kiểm tra độ rộng xung phải lớn hơn 0 và nhỏ hơn chu kỳ 20000 µs; giới hạn **1150–1650 µs** là dải hiệu chuẩn cụ thể của servo lái. ESC dùng kênh riêng và có thể được cập nhật qua `PWM_SetPulseUs(PWM_ESC_CHANNEL, pulse_us)` theo dải do nhà sản xuất ESC quy định.

## Xét độ trôi của BMI088 và đề xuất phương án hiệu chuẩn (Calibration)

### 1. Mô hình sai số của cảm biến BMI088

#### 1.1. Mô hình đo của con quay hồi chuyển (Gyroscope)

Tín hiệu vận tốc góc đo được từ gyroscope có thể được mô hình hóa như sau:

$$
\omega_m(t)=\omega(t)+b_g(t)+n_g(t)
$$

Trong đó:

- $\omega_m(t)$: vận tốc góc đo được từ cảm biến.
- $\omega(t)$: vận tốc góc thực tế.
- $b_g(t)$: sai lệch hệ thống (bias) của gyroscope, có thể thay đổi theo thời gian.
- $n_g(t)$: nhiễu đo của gyroscope.

Trong khoảng thời gian ngắn, có thể giả thiết bias không đổi:

$$
b_g(t)\approx C
$$

Khi đó:

$$
\omega_m(t)=\omega(t)+C+n_g(t)
$$

Nếu bỏ qua nhiễu ngẫu nhiên, sai số góc tích lũy do bias không đổi là:

$$
\boxed{\Delta\theta(t)\approx Ct}
$$

Như vậy, ngay cả khi bias không thay đổi theo thời gian, quá trình tích phân vận tốc góc vẫn tạo ra sai số góc tăng tuyến tính.

Ví dụ, nếu gyroscope có bias bằng $0.1^\circ/\mathrm{s}$, sau 60 giây sai số góc tích lũy sẽ xấp xỉ:

$$
\Delta\theta=0.1\times60=6^\circ
$$

#### 1.2. Mô hình đo của gia tốc kế (Accelerometer)

Tương tự, gia tốc kế được mô hình hóa bởi:

$$
\mathbf a_m(t)=\mathbf a(t)+\mathbf b_a(t)+\mathbf n_a(t)
$$

Trong đó:

- $\mathbf a_m(t)$: vector gia tốc riêng đo được.
- $\mathbf a(t)$: vector gia tốc riêng thực tế.
- $\mathbf b_a(t)$: vector bias của accelerometer.
- $\mathbf n_a(t)$: vector nhiễu đo.

Khi cảm biến đứng yên, gia tốc kế vẫn đo được tác động của trọng trường. Với quy ước trục $+Z$ của cảm biến hướng lên trên, vector gia tốc riêng kỳ vọng là:

$$
\mathbf a_{\mathrm{expected}}=
\begin{bmatrix}
0\\0\\g
\end{bmatrix},
\qquad
g=9.80665\ \mathrm{m/s^2}
$$

Do đó, sai lệch giữa giá trị trung bình đo được và vector kỳ vọng có thể được sử dụng để ước lượng bias của accelerometer.

### 2. Phân biệt bias, noise và drift

**Bias (sai lệch hệ thống):** Thành phần sai số có giá trị trung bình khác không. Đối với gyroscope đứng yên, bias được xác định thông qua vận tốc góc trung bình đo được.

**Noise (nhiễu đo):** Thành phần dao động ngẫu nhiên của tín hiệu quanh giá trị trung bình. Nhiễu gây ra sai số trong phép đo tức thời và ảnh hưởng đến kết quả tích phân.

**Bias drift (độ trôi bias):** Hiện tượng bias thay đổi theo thời gian, có thể do nhiệt độ, quá trình ổn định sau khi khởi động và các yếu tố vật lý khác.

**Orientation drift (độ trôi góc):** Sai số góc tích lũy khi tích phân vận tốc góc đo được. Hiện tượng này có thể xuất hiện ngay cả khi bias không đổi.

Trong lần hiệu chuẩn hiện tại, độ phân tán của các mẫu đo được đánh giá thông qua độ lệch chuẩn mẫu:

$$
s=\sqrt{\frac{\sum_{k=1}^{N}(x_k-\mu)^2}{N-1}}
$$

Trong đó $\mu$ là trung bình mẫu và $N$ là số lượng mẫu.

Giá trị này phản ánh mức dao động ngắn hạn của tín hiệu khi cảm biến đứng yên và có thể dùng để kiểm tra nhiễu hoặc phát hiện chuyển động trong quá trình hiệu chuẩn.

Tuy nhiên, **độ lệch chuẩn đo trong khoảng một giây không phản ánh trực tiếp độ bất ổn bias dài hạn hoặc độ trôi theo nhiệt độ**. Để đánh giá các đặc tính này cần thực hiện phép đo trong thời gian dài hơn, có thể kết hợp phân tích Allan variance.

### 3. Phương án hiệu chuẩn ban đầu (Startup Calibration)

#### 3.1. Điều kiện thực hiện

Hàm `IMU_calib()` được gọi một lần sau khi cấp nguồn, với các điều kiện:

- BMI088 được giữ cố định, không chuyển động.
- Trục $+Z$ của cảm biến hướng thẳng lên trên.
- Cảm biến được khởi tạo và giao tiếp thông qua SPI1.

Hàm thực hiện khởi tạo SPI1 và BMI088, sau đó thu thập 500 mẫu dữ liệu từ accelerometer và gyroscope.

Khoảng cách giữa các lần đọc mẫu là 2 ms. Vì vậy, vòng lặp hiệu chuẩn mất khoảng:

$$
T_{\mathrm{calib}}\approx500\times2\ \mathrm{ms}=1\ \mathrm{s}
$$

Tính cả thời gian khởi tạo và cấu hình thanh ghi, thời gian thực hiện toàn bộ hàm dự kiến khoảng 1,1 giây. Thời gian thực tế có thể thay đổi do độ trễ HAL và thời gian truyền SPI.

#### 3.2. Tính trung bình mẫu

Dữ liệu thô từ cảm biến được biểu diễn dưới dạng số nguyên có dấu (signed integer counts).

Trong quá trình hiệu chuẩn, driver tính trung bình cộng tích lũy cho cả sáu trục, gồm ba trục gia tốc và ba trục vận tốc góc.

Với mẫu đo thứ $n$, giá trị trung bình được cập nhật theo:

$$
\boxed{\mu_n=\mu_{n-1}+\frac{x_n-\mu_{n-1}}{n}}
$$

Phương pháp này không yêu cầu lưu toàn bộ lịch sử mẫu đo, giúp tiết kiệm bộ nhớ trên vi điều khiển.

#### 3.3. Chuyển đổi dữ liệu thô sang đơn vị vật lý

Driver giả thiết BMI088 được cấu hình với 16-bit signed integer:

- Dải đo accelerometer: $\pm3g$.
- Dải đo gyroscope: $\pm2000^\circ/\mathrm{s}$.

Từ đó ta có hệ số:

$$
a_{\mathrm{scale}}=\frac{9.80665}{10920}
\quad\mathrm{m/s^2/count}
$$

$$
\omega_{\mathrm{scale}}=\frac{1}{16.4}
\quad (^\circ/\mathrm{s})/\mathrm{count}
$$

Các hệ số này chỉ đúng khi cấu hình dải đo thực tế của BMI088 tương ứng với các giá trị nêu trên.

#### 3.4. Ước lượng bias của gyroscope

Do cảm biến đứng yên trong quá trình hiệu chuẩn:

$$
\boldsymbol\omega_{\mathrm{true}}=\mathbf0
$$

Giá trị trung bình đo được được xem là ước lượng bias ban đầu.

Đối với trục $i$:

$$
\boxed{b_{g,i}=\mu_{g,i}\omega_{\mathrm{scale}}}
$$

Trong đó $\mu_{g,i}$ là giá trị trung bình dữ liệu thô trên trục tương ứng.

#### 3.5. Ước lượng bias của accelerometer

Với cảm biến đứng yên và trục $+Z$ hướng lên trên:

$$
\mathbf a_{\mathrm{expected}}=
\begin{bmatrix}
0\\0\\9.80665
\end{bmatrix}
\ \mathrm{m/s^2}
$$

Bias của từng trục được xác định bởi:

$$
\boxed{b_{a,i}=\mu_{a,i}a_{\mathrm{scale}}-a_{\mathrm{expected},i}}
$$
30/11/2026
Teleoperation và ghi/hiển thị telemetry
·	Cập nhật cửa sổ teleoperation: điều khiển bằng bàn phím và tay cầm Linux joystick, có dead-man, giới hạn ga/góc lái, nút dừng khẩn cấp và reset khi đã nhả điều khiển. Hiển thị trạng thái kết nối, tần số gửi lệnh và phản hồi PWM/trạng thái an toàn từ MCU.
·	Bổ sung xuất đồ thị telemetry IMU từ CSV thành PNG và PDF cho gia tốc kế, con quay hồi chuyển và đồ thị tổng hợp. Đồ thị dùng lọc Butterworth thông thấp zero-phase bậc 4 ở 9 Hz, giữ khoảng trống khi dữ liệu bị gián đoạn và xử lý theo từng khối khi vẽ.
·	Thêm script cài đặt ground station, script tạo dữ liệu IMU tổng hợp và các script hỗ trợ build/gọi kiểm tra actuator interfaces, actuator task, ground station và desktop entry.
·	Thu thập dữ liệu IMU vào imu_data.csv và tạo imu_fft.m để khảo sát tín hiệu miền thời gian/miền tần số bằng FFT một phía; tần số lấy mẫu được suy ra từ timestamp ROS, có tùy chọn cửa sổ Hann và loại bỏ DC.
·	Cập nhật README hướng dẫn sử dụng và ghi chú quy trình tương ứng.

Phương pháp này chỉ hợp lệ đối với tư thế hiệu chuẩn đã quy định. Để xác định bias của accelerometer độc lập với tư thế đặt cảm biến, cần thực hiện hiệu chuẩn ở nhiều tư thế đã biết.
30/11/2026
Teleoperation và ghi/hiển thị telemetry
·	Cập nhật cửa sổ teleoperation: điều khiển bằng bàn phím và tay cầm Linux joystick, có dead-man, giới hạn ga/góc lái, nút dừng khẩn cấp và reset khi đã nhả điều khiển. Hiển thị trạng thái kết nối, tần số gửi lệnh và phản hồi PWM/trạng thái an toàn từ MCU.
·	Bổ sung xuất đồ thị telemetry IMU từ CSV thành PNG và PDF cho gia tốc kế, con quay hồi chuyển và đồ thị tổng hợp. Đồ thị dùng lọc Butterworth thông thấp zero-phase bậc 4 ở 9 Hz, giữ khoảng trống khi dữ liệu bị gián đoạn và xử lý theo từng khối khi vẽ.
·	Thêm script cài đặt ground station, script tạo dữ liệu IMU tổng hợp và các script hỗ trợ build/gọi kiểm tra actuator interfaces, actuator task, ground station và desktop entry.
·	Thu thập dữ liệu IMU vào imu_data.csv và tạo imu_fft.m để khảo sát tín hiệu miền thời gian/miền tần số bằng FFT một phía; tần số lấy mẫu được suy ra từ timestamp ROS, có tùy chọn cửa sổ Hann và loại bỏ DC.
·	Cập nhật README hướng dẫn sử dụng và ghi chú quy trình tương ứng.

### 4. Hiệu chỉnh dữ liệu trong quá trình vận hành

Sau khi hoàn thành hiệu chuẩn, driver lưu các giá trị bias của sáu trục.

Mỗi lần gọi `IMU_read()`, dữ liệu thô được chuyển đổi sang đơn vị vật lý, sau đó trừ đi bias đã ước lượng:

$$
\boxed{\boldsymbol\omega_{\mathrm{corrected}}=
\boldsymbol\omega_m-\hat{\mathbf b}_{g,0}}
$$

$$
\boxed{\mathbf a_{\mathrm{corrected}}=
\mathbf a_m-\hat{\mathbf b}_{a,0}}
$$
30/11/2026
Teleoperation và ghi/hiển thị telemetry
·	Cập nhật cửa sổ teleoperation: điều khiển bằng bàn phím và tay cầm Linux joystick, có dead-man, giới hạn ga/góc lái, nút dừng khẩn cấp và reset khi đã nhả điều khiển. Hiển thị trạng thái kết nối, tần số gửi lệnh và phản hồi PWM/trạng thái an toàn từ MCU.
·	Bổ sung xuất đồ thị telemetry IMU từ CSV thành PNG và PDF cho gia tốc kế, con quay hồi chuyển và đồ thị tổng hợp. Đồ thị dùng lọc Butterworth thông thấp zero-phase bậc 4 ở 9 Hz, giữ khoảng trống khi dữ liệu bị gián đoạn và xử lý theo từng khối khi vẽ.
·	Thêm script cài đặt ground station, script tạo dữ liệu IMU tổng hợp và các script hỗ trợ build/gọi kiểm tra actuator interfaces, actuator task, ground station và desktop entry.
·	Thu thập dữ liệu IMU vào imu_data.csv và tạo imu_fft.m để khảo sát tín hiệu miền thời gian/miền tần số bằng FFT một phía; tần số lấy mẫu được suy ra từ timestamp ROS, có tùy chọn cửa sổ Hann và loại bỏ DC.
·	Cập nhật README hướng dẫn sử dụng và ghi chú quy trình tương ứng.


Hàm `IMU_getCalibration()` cung cấp các giá trị bias và độ lệch chuẩn mẫu đã tính toán trong quá trình hiệu chuẩn.

Phương án hiện tại chỉ ước lượng bias một lần tại thời điểm khởi động. Driver chưa thực hiện cập nhật bias liên tục trong quá trình vận hành.

Do đó, phương pháp này có thể loại bỏ phần lớn sai lệch ban đầu nhưng không bảo đảm triệt tiêu hoàn toàn sai số do bias thay đổi theo thời gian.
