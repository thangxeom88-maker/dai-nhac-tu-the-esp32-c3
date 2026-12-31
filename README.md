# Đai nhắc tư thế | ESP32-C3

Đai đo độ nghiêng của thân trên so với tư thế chuẩn đã lưu. Khi độ lệch vượt ngưỡng đủ lâu, đai rung và phát tiếng bíp. Màn hình OLED hiển thị trạng thái ngay trên đai. Điện thoại kết nối trực tiếp với ESP32 để xem góc, căn chỉnh và tải số liệu.

**[Nối dây](#noi-day) · [Nạp chương trình](#nap) · [Thử trên bàn](#thu) · [Xử lý sự cố](#loi)**

> [!WARNING]
> Đây là nguyên mẫu kỹ thuật. Một cảm biến giữa ngực chỉ đo được hướng của thân trên, không đo riêng đầu hoặc cổ. Không dùng để chẩn đoán, điều trị, phát hiện té ngã hay thay người giám sát. Chưa xác nhận độ an toàn khi đeo trên người.

## Hình ảnh thực tế

| Cận cảnh bo mạch · 53° | Bo mạch cấp nguồn qua USB · 64° |
| :---: | :---: |
| ![Bo mạch ESP32-C3 với màn hình OLED hiển thị 53° và trạng thái Sẵn sàng](images/mach-53.jpg) | ![Bo mạch nối USB trên bàn thử, OLED hiển thị 64° và trạng thái Sẵn sàng](images/mach-64.jpg) |

Ở ảnh bên trái, ESP32-C3 nằm ngay dưới đầu cáp USB. Từ trái sang phải ở hàng dưới là module rung, cảm biến MPU6050 và còi.

**53° và 64°** là số đọc khi cầm bo mạch trên tay để thử cảm biến. OLED hiện **Sẵn sàng** khi máy chưa bắt đầu theo dõi. Xem [cách thử rung và còi](#thu).

## Nguyên lý

```mermaid
flowchart LR
    A["MPU6050"] -->|I²C| B["ESP32-C3"]
    B --> C["OLED 128 × 32"]
    B --> D["Motor rung và còi"]
    B <-->|Wi-Fi và WebSocket| E["Trình duyệt"]
```

Chương trình kết hợp gia tốc kế và con quay hồi chuyển để ước lượng hướng thẳng đứng. Khi motor rung, bộ lọc tạm bỏ qua gia tốc kế để giảm nhiễu. Chế độ **mọi hướng** đo góc giữa hướng hiện tại và hướng chuẩn. Chế độ **chỉ nghiêng phải** dùng hiệu góc nghiêng ngang theo phía phải của người đeo.

| Tham số mặc định khi chưa lưu cài đặt | Giá trị |
|---|---|
| Bắt đầu nhắc | Lệch trên 8° trong 3 giây, bỏ qua lúc chuyển động nhanh |
| Tắt nhắc | Độ lệch giảm xuống dưới 4° |
| Một đợt nhắc | Tối đa 8 giây, rung 0,5 giây rồi nghỉ 0,3 giây, bíp xen kẽ |
| Nghỉ sau đợt nhắc hết thời gian | 10 giây khi tự canh, 20 giây trong buổi tập |
| Buổi tập thủ công | 5 phút, chỉnh được từ 1 đến 15 phút |
| Lịch sử | Tối đa 20 bản tóm tắt, tải CSV của buổi gần nhất |

Ví dụ, khi độ lệch giảm từ 10° xuống 6°, đợt nhắc đang chạy vẫn tiếp tục. Khi giảm xuống 3°, đai ngừng nhắc. Hai ngưỡng khác nhau giúp hạn chế bật tắt liên tục.

<a id="noi-day"></a>
## Linh kiện và nối dây

Dùng một ESP32-C3 SuperMini và mỗi module dưới đây một chiếc. Chọn module tương thích nguồn và tín hiệu 3,3 V. Đọc số GPIO in trên bo trước khi nối.

| Module | Chân module → ESP32-C3 | Ghi chú |
|---|---|---|
| MPU6050 GY-521 | SDA → GPIO6, SCL → GPIO7, AD0 → GND | Địa chỉ `0x68` |
| OLED SSD1306 0,91″, 128 × 32 | SDA → GPIO6, SCL → GPIO7 | Chung bus I²C, địa chỉ `0x3C` |
| Module rung có mạch điều khiển | IN → GPIO3 | Đặt bên phải, cách cảm biến trên 8 cm |
| Module còi 3 chân | IN hoặc S → GPIO10 | Mặc định dùng còi chủ động |
| Nút nhấn tùy chọn | GPIO5 ↔ nút ↔ GND | Nhấn ngắn để điều khiển, giữ 1,5 giây để căn chỉnh hoặc xác nhận |
| LED tùy chọn | GPIO1 → 330 Ω → cực dương LED, cực âm → GND | Báo trạng thái |

Cả bốn module dùng VCC → 3V3 và GND → GND chung. **Không nối motor rời trực tiếp vào GPIO.** Cố định cảm biến ở giữa đai, ngang xương ức, mặt chip hướng ra ngoài và mũi tên Y hướng lên.

**Nguồn thử trên bàn** — Ngắt giắc pin trước khi cắm USB vào ESP32. Bản lắp dùng pin và công tắc đã bỏ diode cách ly và tụ bổ sung. Chưa kiểm chứng đường nguồn pin, khả năng ổn áp và dòng khởi động của motor trên từng bo SuperMini. Không cấp đồng thời USB và pin. Không đeo khi sạc hoặc khi mạch còn hở.

<a id="nap"></a>
## Nạp chương trình

1. Tải toàn bộ kho bằng **Code → Download ZIP** rồi giải nén. Trong Arduino IDE, cài **esp32 by Espressif Systems** phiên bản 3.x. Mã dùng các thư viện có sẵn trong gói này.
2. Trong thư mục `nhac_tu_the`, sao chép [wifi_local.h.example](nhac_tu_the/wifi_local.h.example) thành `wifi_local.h`. Thay chuỗi mẫu của `AP_PASS` bằng mật khẩu riêng dài 8–63 ký tự ASCII. Tệp này được loại khỏi Git.
3. Mở [nhac_tu_the.ino](nhac_tu_the/nhac_tu_the.ino). Chọn **ESP32C3 Dev Module**, **USB CDC On Boot → Enabled** và cổng của bo đang kết nối.
4. Bấm **Verify**, sau đó **Upload**. Mở Serial Monitor ở **115200 baud** để xem thông tin khởi động.
5. Trên điện thoại, kết nối Wi-Fi **NhacTuThe** bằng mật khẩu vừa đặt. Giữ kết nối khi điện thoại báo mạng không có Internet. Mở [http://192.168.4.1](http://192.168.4.1).

Chỉ chia sẻ mật khẩu với người được phép điều khiển đai. Giao diện dùng HTTP cục bộ. Giữ riêng các tệp CSV và thông tin cá nhân.

<a id="thu"></a>
## Thử trên bàn trước khi sử dụng

1. Gắn đai lên một giá thẳng đứng, giữ cảm biến đứng yên. Bấm **Thử rung và còi** để kiểm tra hai đầu ra độc lập với việc căn chỉnh.
2. Chọn **Căn chỉnh cho bà** trong giao diện. Dùng giá làm mốc, làm theo trình tự đo và kiểm tra chiều nghiêng. Nghiêng sang phải theo hướng người đeo phải cho góc ngang dương.
3. Khi bật lại, giữ giá lệch dưới 4° so với mốc trong 3 giây để máy tự canh. Nếu đai đã dịch chuyển, kiểm tra vị trí rồi chọn **Xác nhận đai ngực (10 giây)**. Khi thay đổi cách gắn cảm biến, hãy căn chỉnh lại từ đầu.
4. Đợi máy bắt đầu theo dõi. Nghiêng giá từ từ khoảng 12° và giữ 4 giây. Với cài đặt mặc định, đai sẽ nhắc. Đưa giá về gần mốc để kiểm tra việc ngừng nhắc.
5. Dừng buổi thử và tải CSV trước khi tắt nguồn. Tệp dữ liệu chi tiết nằm trong RAM.

> [!CAUTION]
> Không đặt cụm motor và còi gần thiết bị y tế cấy ghép. Xem [khuyến cáo của FDA về nam châm và thiết bị cấy ghép](https://www.fda.gov/radiation-emitting-products/cell-phones/magnets-cell-phones-and-smart-watches-may-affect-pacemakers-and-other-implanted-medical-devices). Trước khi cân nhắc dùng cho người bệnh, cần được chuyên viên phục hồi chức năng đánh giá.

<a id="loi"></a>
## Xử lý sự cố

| Hiện tượng | Kiểm tra trước |
|---|---|
| OLED hiện **Sẵn sàng** nhưng nghiêng vẫn im | Máy chưa theo dõi. Xác nhận đai, kiểm tra chế độ tự canh hoặc bắt đầu buổi thủ công. |
| Thử rung được nhưng nghiêng trái vẫn im | Chọn nhắc mọi hướng, kiểm tra thời gian trễ và thời gian nghỉ. |
| Còi kêu liên tục | Kiểm tra kiểu kích mức cao hoặc thấp trong Cài đặt. |
| OLED trống hoặc mất cảm biến | Kiểm tra nguồn, GND, SDA/SCL và địa chỉ I²C. Nếu OLED dùng `0x3D`, sửa `ADDR_OLED`. |
| Máy khởi động lại lúc motor chạy | Ngừng thử, kiểm tra sụt áp và khả năng cấp dòng của nguồn. |
| Báo thiếu `wifi_local.h` | Kiểm tra tên và phần mở rộng của bản sao, đặt cạnh tệp chính. |

## Công cụ kiểm tra

- [Thử linh kiện](test_linh_kien/test_linh_kien.ino) lần lượt thử cảm biến, motor và còi. Chương trình phát xung thử, cách điều khiển còi có thể khác chương trình chính.
- [Dò lỗi dây](do_loi_day/do_loi_day.ino) hỗ trợ tìm nhầm chân tín hiệu. Kiểm tra sơ đồ và tháo các tải ngoài trước khi chạy.
- [Kiểm thử logic](tests/logic.cpp) kiểm tra ngưỡng, thời gian chờ, nhịp cảnh báo và điều kiện tự canh trên máy tính.

Hai chương trình Arduino phụ sẽ thay thế chương trình chính nếu nạp vào bo. Chỉ thử trên bàn và nạp lại chương trình chính sau khi kiểm tra.

Chạy kiểm thử từ thư mục gốc trên máy có trình biên dịch C++17:

```sh
g++ -std=c++17 tests/logic.cpp -o test_logic
./test_logic
```

Kiểm thử phần tính toán không xác nhận hoạt động của phần cứng, Wi-Fi hoặc độ chính xác khi đeo.
