# Chạy project bằng Python 3.10

Thực hiện trên **máy phát triển**, trong **Windows Command Prompt (CMD)**.
Project đã có environment Python 3.10 tại `work\venv310`; không cần tải lại Python hoặc thay đổi Python 3.14 của máy.

## Bước 1 — Mở folder project

**Mục đích:** Chạy lệnh từ đúng thư mục.

```bat
cd /d D:\AI_In_Action\L2\real2sim-n3-09b
```

**Output mong đợi:** CMD hiển thị đường dẫn project trước dấu `>`.

## Bước 2 — Kiểm tra Python 3.10

**Mục đích:** Xác nhận environment có sẵn hoạt động.

```bat
work\venv310\Scripts\python.exe --version
```

**Output mong đợi:** `Python 3.10.22`.

Nếu không tìm thấy file hoặc interpreter không chạy được, dừng tại đây. Không dùng `py -3.10` để thay thế: Python Launcher hiện chưa nhận diện bản 3.10 riêng của project.

## Bước 3 — Cài dependencies

**Mục đích:** Cài project và dependencies vào đúng environment Python 3.10.

```bat
if not exist work\tmp mkdir work\tmp
set "TEMP=%CD%\work\tmp"
set "TMP=%TEMP%"
work\venv310\Scripts\python.exe -m pip install -e ".[dev]"
```

**Output mong đợi:** Cài đặt hoàn tất, không có `ERROR`. Các package đã có sẽ hiện `Requirement already satisfied`; chỉ phần còn thiếu cần tải thêm.

## Bước 4 — Chạy offline tests

**Mục đích:** Kiểm tra project hoạt động trong environment Python 3.10.

```bat
work\venv310\Scripts\python.exe -m pytest -q
```

**Output mong đợi:** `43 passed ...` với suite hiện tại, không có test failed. Số tests có thể thay đổi khi source được cập nhật.

## Bước 5 — Dùng Python 3.10 cho những lần sau

**Mục đích:** Tiếp tục dùng đúng interpreter mà không đổi cấu hình Python của máy.

Mỗi lần mở CMD, vào project bằng lệnh ở bước 1. Khi chạy project, gọi trực tiếp:

```bat
work\venv310\Scripts\python.exe -m real2sim_carla.probe --help
```

**Output mong đợi:** CLI help liệt kê `capture`, `build`, `run`, `evaluate`.

Không cần activate environment. Trong các hướng dẫn khác, thay `.venv\Scripts\python.exe` bằng `work\venv310\Scripts\python.exe`.

## Tùy chọn — Gõ ngắn bằng activation

**Mục đích:** Dùng lệnh `python` thay cho đường dẫn dài trong cửa sổ CMD hiện tại.

```bat
work\venv310\Scripts\activate.bat
python --version
```

**Output mong đợi:** `Python 3.10.22`. Sau đó có thể dùng `python -m pytest -q`.

Thoát bằng `deactivate` hoặc đóng CMD. Activation chỉ ảnh hưởng cửa sổ CMD hiện tại, không tự đổi theo folder khi dùng `cd`.

> Các bước trên dành cho phần offline. Chạy CARLA thật còn cần CARLA Python API 0.9.16 và ScenarioRunner v0.9.16 trong cùng environment. Offline tests pass chưa chứng minh CARLA runtime pass.
