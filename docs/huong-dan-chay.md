# Hướng dẫn chạy trên hai máy

Hiện project có probe hai xe; chưa có web UI, nhận nuScenes hoặc xử lý video `.mp4`. Luồng dưới được code hỗ trợ qua `--host`/`--port`, nhưng chưa có runtime evidence trên hai máy thật.

Tất cả câu lệnh dùng **Windows CMD**. Làm phần A trên máy CARLA trước, sau đó làm phần B trên máy phát triển.

| Thành phần | Máy cài/chạy | Vai trò |
|---|---|---|
| CARLA simulator (`CarlaUE4.exe`, maps, physics) | Máy CARLA | Chạy mô phỏng, cần GPU |
| Python package `carla==0.9.16` | Máy phát triển | Gửi lệnh tới simulator qua mạng; không chứa simulator/maps |
| Thư mục `PythonAPI` của CARLA 0.9.16 | Copy từ máy CARLA sang máy phát triển | Cung cấp thêm modules, gồm `agents`, cho ScenarioRunner |
| ScenarioRunner và project | Máy phát triển | Thực thi scenario và lưu kết quả |

Đường dẫn trong hướng dẫn:

| Đường dẫn | Nằm trên máy nào? | Có sẵn hay cần tạo? |
|---|---|---|
| `D:\CARLA_0.9.16` | Máy CARLA | Thư mục giải nén simulator ở A1; thay nếu bạn giải nén ở nơi khác |
| `D:\AI_In_Action\L2\real2sim-n3-09b` | Máy phát triển hiện tại | Project đã có sẵn |
| `work\venv310\Scripts\python.exe` | Máy phát triển, tính từ thư mục project | Environment đã có sẵn trên máy hiện tại |
| `D:\CARLA_Client_0.9.16` | Máy phát triển | Bạn tạo ở B2 để chứa thư mục copy; tên do hướng dẫn đề xuất |
| `D:\scenario_runner` | Máy phát triển | Lệnh `git clone` ở B2 tự tạo |
| `artifacts\...` | Máy phát triển, bên trong project | Project tự tạo khi chạy thành công |

`192.168.1.50` chỉ là **IP ví dụ của máy CARLA**. Lấy IP thật ở A2 để điền vào B3. Nếu dùng đường dẫn khác, thay cả trong câu lệnh và biến cấu hình tương ứng.

```mermaid
flowchart LR
    subgraph DEV[Máy phát triển]
        P[Project + CARLA Python API + ScenarioRunner]
        F[Road profile / Probe / Logs / Report]
        P --> F
    end
    subgraph SIM[Máy CARLA]
        C[CARLA server 0.9.16]
    end
    P <-->|LAN hoặc VPN| C
```

## A. Máy CARLA — chỉ chạy simulator

### 1. Chuẩn bị và bật CARLA

**Mục đích:** Mở simulator để máy phát triển kết nối. Thao tác trên **máy CARLA**.

- Tải và giải nén [CARLA 0.9.16 cho Windows](https://github.com/carla-simulator/carla/releases/tag/0.9.16) vào `D:\CARLA_0.9.16`.
- Chạy:

```bat
cd /d D:\CARLA_0.9.16
CarlaUE4.exe
```

**Output mong đợi:** Cửa sổ CARLA hiển thị map. Giữ server chạy, không chạy script tạo traffic hoặc client điều khiển tick khác.

### 2. Lấy IP và mở kết nối mạng

**Mục đích:** Cho máy phát triển truy cập CARLA.

```bat
ipconfig
```

Ghi lại IPv4 của adapter Wi-Fi/Ethernet đang kết nối, ví dụ `192.168.1.50`; không lấy IP của adapter WSL hoặc adapter đã disconnected. Hai máy có thể dùng chung Wi-Fi, nhưng mạng Guest/AP isolation có thể chặn kết nối giữa các máy.

Trên **máy CARLA**, mở **Windows Defender Firewall with Advanced Security → Inbound Rules → New Rule → Port → TCP**, nhập `2000,2001`, chọn **Allow the connection**, chọn profile mạng đang dùng và đặt tên rule `CARLA`. Thao tác này có thể yêu cầu quyền administrator.

**Output mong đợi:** Có IP máy CARLA; kết nối thực tế được kiểm tra ở bước B4.

## B. Máy phát triển — chạy toàn bộ project

Toàn bộ lệnh phần B chạy trên **máy phát triển**. Bắt đầu tại thư mục project và giữ cùng cửa sổ CMD cho đến khi xong; không chạy những lệnh này trên máy CARLA.

### 1. Cài environment của project — lần đầu

**Mục đích:** Dùng environment Python 3.10 có sẵn của project và cài dependencies. Cần Git; không tạo lại environment.

```bat
cd /d D:\AI_In_Action\L2\real2sim-n3-09b
work\venv310\Scripts\python.exe --version
if not exist work\tmp mkdir work\tmp
set "TEMP=%CD%\work\tmp"
set "TMP=%TEMP%"
work\venv310\Scripts\python.exe -m pip install -e ".[dev]"
```

**Output mong đợi:** `Python 3.10.22` và cài thành công, không có `ERROR`. Nếu không tìm thấy interpreter, dừng bước này; environment có sẵn chỉ áp dụng cho máy hiện tại. Không dùng `py -3.10` thay thế trên máy này vì Python Launcher chưa nhận diện bản 3.10 riêng. Xem thêm [hướng dẫn Python 3.10](huong-dan-python310.md).

### 2. Cài CARLA client và ScenarioRunner — lần đầu

**Mục đích:** Cài các Python libraries trên **máy phát triển** để điều khiển simulator. Máy này vẫn cần CARLA client, nhưng không cần tải toàn bộ CARLA simulator.

**2a. Copy thư mục bổ trợ từ máy CARLA.**

1. Trên **máy CARLA**, mở File Explorer, tìm `D:\CARLA_0.9.16\PythonAPI` trong package đã giải nén ở A1.
2. Copy nguyên thư mục `PythonAPI` qua USB hoặc thư mục chia sẻ mạng.
3. Trên **máy phát triển**, tạo thư mục `D:\CARLA_Client_0.9.16`, rồi paste `PythonAPI` vào đó. Đường dẫn này do bạn tạo, không có sẵn sau khi cài Python.

```text
Máy CARLA:       D:\CARLA_0.9.16\PythonAPI
                          ↓ copy qua USB hoặc mạng
Máy phát triển:  D:\CARLA_Client_0.9.16\PythonAPI
```

Kiểm tra trên máy phát triển:

```bat
dir D:\CARLA_Client_0.9.16\PythonAPI\carla\agents
```

**Output mong đợi:** Liệt kê nội dung thư mục `agents`. Nếu báo không tìm thấy, kiểm tra vị trí paste; không để lồng thành `PythonAPI\PythonAPI`.

**2b. Cài Python client trên máy phát triển.** Tại CMD ở thư mục project:

```bat
work\venv310\Scripts\python.exe -m pip install carla==0.9.16
work\venv310\Scripts\python.exe -c "import carla; print(carla.__file__)"
```

**Output mong đợi:** Cài thành công và in đường dẫn package `carla` trong `work\venv310`. Lệnh `pip install carla` chỉ cài Python client để `import carla`, không tải `CarlaUE4.exe` hay maps. Bước copy ở 2a và bước cài này đều cần thực hiện.

**2c. Tải ScenarioRunner và cài dependencies trên máy phát triển.**

```bat
git clone --branch v0.9.16 --depth 1 https://github.com/carla-simulator/scenario_runner.git D:\scenario_runner
work\venv310\Scripts\python.exe -m pip install -r D:\scenario_runner\requirements.txt
git -C D:\scenario_runner describe --tags --exact-match HEAD
git -C D:\scenario_runner rev-parse HEAD
git -C D:\scenario_runner status --porcelain
```

**Output mong đợi:** Có `D:\scenario_runner\scenario_runner.py`; cài thành công; tag là `v0.9.16`, commit là `94ff3b8af752bad2b9d464ad5105868906aa34c0`, lệnh cuối không in gì. Không sửa source ScenarioRunner. Nếu thư mục đích đã tồn tại, kiểm tra bằng ba lệnh `git` trên; chỉ bỏ qua `clone` khi đúng version và checkout sạch. Không xóa hoặc ghi đè checkout khác.

### 3. Khai báo cấu hình — mỗi lần mở CMD

**Mục đích:** Khai báo IP **máy CARLA** và đường dẫn libraries **trên máy phát triển**. Thay `192.168.1.50` bằng IP lấy ở A2; không dùng IP của máy phát triển.

```bat
cd /d D:\AI_In_Action\L2\real2sim-n3-09b
set "CARLA_HOST=192.168.1.50"
set "CARLA_PORT=2000"
set "CARLA_ROOT=D:\CARLA_Client_0.9.16"
set "SCENARIO_RUNNER_ROOT=D:\scenario_runner"
set "PYTHONPATH=%CARLA_ROOT%\PythonAPI\carla;%SCENARIO_RUNNER_ROOT%;%PYTHONPATH%"
```

**Output mong đợi:** Các lệnh `set` không in output. `CARLA_ROOT` ở đây trỏ tới thư mục client trên máy phát triển, không phải thư mục simulator trên máy CARLA. Giữ cửa sổ CMD này cho các bước sau; mở CMD mới phải chạy lại B3. Không dùng `127.0.0.1` vì hai máy khác nhau.

### 4. Kiểm tra offline và kết nối

**Mục đích:** Xác nhận project chạy được và truy cập đúng server.

```bat
work\venv310\Scripts\python.exe -m pytest -q
work\venv310\Scripts\python.exe -c "import os, carla; c=carla.Client(os.environ['CARLA_HOST'], int(os.environ['CARLA_PORT'])); c.set_timeout(10.0); print('Client:', c.get_client_version()); print('Server:', c.get_server_version()); print('Map:', c.get_world().get_map().name); print('Synchronous:', c.get_world().get_settings().synchronous_mode)"
```

**Output mong đợi:** Tests pass; `Client: 0.9.16`, `Server: 0.9.16`, tên map và `Synchronous: False`. Nếu `import carla` lỗi, kiểm tra B2b; nếu timeout, kiểm tra server, IP và firewall. Chỉ tiếp tục khi kết nối thành công và đúng hai version. Offline pass chưa phải runtime pass.

### 5. Capture road profile

**Mục đích:** Đọc lane và kích thước xe thực tế từ CARLA.

```bat
work\venv310\Scripts\python.exe -m real2sim_carla.probe capture --host %CARLA_HOST% --port %CARLA_PORT% --output artifacts\road-real-01.json
```

**Output mong đợi:** `Captured profile: artifacts\road-real-01.json`. File nằm tại `D:\AI_In_Action\L2\real2sim-n3-09b\artifacts\road-real-01.json` trên máy phát triển. World trên server phải trống; command tạm spawn xe để đo rồi destroy. Nếu `No eligible lane found`, bước này chưa thành công: map hiện tại chưa có lane phù hợp để probe, không tiếp tục build và không thay bằng synthetic profile.

### 6. Build scenario

**Mục đích:** Sinh OpenSCENARIO và validate schema.

```bat
work\venv310\Scripts\python.exe -m real2sim_carla.probe build --road artifacts\road-real-01.json --output artifacts\probe-real-01
```

**Output mong đợi:** `Offline schema validation passed. CARLA runtime NOT RUN.` Thư mục output có `manifest.json`, `road.json`, `probe.json`, `probe.xosc`.

### 7. Chạy probe

**Mục đích:** ScenarioRunner điều khiển hai xe trên server và thu observations.

Giữ nguyên map đã capture, không chạy client khác điều khiển tick.

```bat
work\venv310\Scripts\python.exe -m real2sim_carla.probe run --host %CARLA_HOST% --port %CARLA_PORT% --bundle artifacts\probe-real-01 --scenario-runner "%SCENARIO_RUNNER_ROOT%" --output artifacts\probe-result-01
echo Exit code: %ERRORLEVEL%
```

**Output mong đợi:** Report JSON; `"passed": true` và exit code `0` khi gate đạt. Exit code `2` nghĩa là chưa đạt hoặc có lỗi. Xe di chuyển trên màn hình chưa đủ để kết luận pass.

### 8. Xem kết quả

**Mục đích:** Đọc report và giữ evidence để kiểm tra lại.

```bat
type artifacts\probe-result-01\compatibility.json
type artifacts\probe-result-01\runtime.log
```

**Output mong đợi:** Report ghi pass/fail và nguyên nhân. Thư mục kết quả chứa `run.json`, `compatibility.json`, `runtime.log`, `results.zip`. Giữ cả thư mục `probe-real-01` và kết quả; mọi file nằm trên máy phát triển, không cần chuyển qua máy CARLA.

## Lưu ý khi chạy lại

- Dùng output mới; CLI không overwrite output có sẵn. Nếu chạy lại toàn bộ B5–B8, đổi tất cả `road-real-01`, `probe-real-01`, `probe-result-01` thành tên tương ứng có hậu tố `02`, cả ở input và output. Nếu chỉ chạy lại B7, giữ bundle cũ và đổi riêng output thành `artifacts\probe-result-02`.
- Không dùng `examples\road.synthetic.json` làm runtime evidence.
- Chưa có lệnh nhận nuScenes/video. Kế hoạch hiện tại đọc nuScenes metadata để lấy trajectory, không tracking từ `.mp4`; phần này chờ runtime gate thật đạt.

