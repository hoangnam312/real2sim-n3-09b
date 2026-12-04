# Hướng dẫn chạy trên hai máy

Project có probe compatibility hai xe và demo giao lộ bằng physics. **Bản mới nhất đã chạy thật qua mạng tới `192.168.101.64:2000`: 20 xe, 60 giây, 30 Hz, đủ car/van/truck/bus, 10 màu, 5 inbound lane từ 3 hướng.** Chưa có web UI, nhận nuScenes hoặc xử lý video `.mp4`.

Nếu môi trường đã cài xong, dùng B3 để cấu hình CMD rồi đến **phần D** để chạy bản mới nhất. Chỉ làm A/B2 khi cần cài đặt hoặc khắc phục kết nối. Phần B5–B8 là probe compatibility; phần C là demo legacy, không phải luồng mặc định mới.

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
| `D:\CARLA_0.9.16` | Máy CARLA | Đường dẫn ví dụ cho simulator ở A1; chưa kiểm tra trên máy CARLA, thay bằng vị trí thực tế |
| `D:\AI_In_Action\L2\real2sim-n3-09b` | Máy phát triển hiện tại | Project đã có sẵn |
| `work\venv310\Scripts\python.exe` | Máy phát triển, tính từ thư mục project | Environment đã có sẵn trên máy hiện tại |
| `D:\AI_In_Action\L2\real2sim-n3-09b\CARLA_Client_0.9.16` | Máy phát triển | Đã xác nhận tồn tại bên trong project; chứa `PythonAPI\carla\agents` |
| `D:\scenario_runner` | Máy phát triển | Đã xác nhận có `scenario_runner.py`; version/checkout sạch vẫn cần kiểm tra ở B2c |
| `artifacts\...` | Máy phát triển, bên trong project | Project tự tạo khi chạy thành công |

`192.168.101.64` là **IP server hiện tại**, đã xác nhận kết nối CARLA server/API `0.9.16` qua port `2000`. Khi IP thay đổi, cập nhật `CARLA_HOST` ở B3 và kiểm tra lại kết nối ở B4. Nếu dùng đường dẫn khác, thay cả trong câu lệnh và biến cấu hình tương ứng.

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

Ghi lại IPv4 của adapter trên **máy CARLA** mà máy phát triển truy cập được. Cấu hình B3 đang dùng `192.168.101.64` theo yêu cầu của bạn; cần đối chiếu với IP thật của server. Nếu kết nối trực tiếp qua Wi-Fi, lấy IPv4 của adapter Wi-Fi đang kết nối, không lấy IP WSL hoặc adapter đã disconnected. Hai máy có thể dùng chung Wi-Fi, nhưng mạng Guest/AP isolation có thể chặn kết nối giữa các máy.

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

Trên máy phát triển hiện tại đã tìm thấy thư mục đích và module `agents` bên dưới; chỉ kiểm tra bằng lệnh `dir`, không cần copy lại. Các bước copy dành cho lúc chuẩn bị máy mới hoặc khi thư mục còn thiếu:

1. Trên **máy CARLA**, mở File Explorer, tìm `D:\CARLA_0.9.16\PythonAPI` trong package đã giải nén ở A1.
2. Copy nguyên thư mục `PythonAPI` qua USB hoặc thư mục chia sẻ mạng.
3. Trên **máy phát triển**, tạo thư mục `CARLA_Client_0.9.16` bên trong project `D:\AI_In_Action\L2\real2sim-n3-09b`, rồi paste `PythonAPI` vào đó. Thư mục này đã có trên máy hiện tại; không phải thư mục do `pip install carla` tạo.

```text
Máy CARLA:       D:\CARLA_0.9.16\PythonAPI (ví dụ, cần đối chiếu trên máy CARLA)
                          ↓ copy qua USB hoặc mạng
Máy phát triển:  D:\AI_In_Action\L2\real2sim-n3-09b\CARLA_Client_0.9.16\PythonAPI
```

Kiểm tra trên máy phát triển:

```bat
dir D:\AI_In_Action\L2\real2sim-n3-09b\CARLA_Client_0.9.16\PythonAPI\carla\agents
```

**Output mong đợi:** Liệt kê nội dung thư mục `agents`. Nếu báo không tìm thấy, kiểm tra vị trí paste; không để lồng thành `PythonAPI\PythonAPI`.

**2b. Cài Python client trên máy phát triển.** Tại CMD ở thư mục project:

Máy hiện tại đã cài client `0.9.16`; có thể bỏ qua lệnh `pip install` và chạy lệnh `import` để kiểm tra.

```bat
work\venv310\Scripts\python.exe -m pip install carla==0.9.16
work\venv310\Scripts\python.exe -c "import carla; print(carla.__file__)"
```

**Output mong đợi:** Cài thành công và in đường dẫn package `carla` trong `work\venv310`. Lệnh `pip install carla` chỉ cài Python client để `import carla`, không tải `CarlaUE4.exe` hay maps. Bước copy ở 2a và bước cài này đều cần thực hiện.

**2c. Tải ScenarioRunner và cài dependencies trên máy phát triển.**

Máy hiện tại đã có `D:\scenario_runner\scenario_runner.py`: bỏ qua lệnh `git clone`, kiểm tra version bằng ba lệnh `git` bên dưới trước khi cài requirements. Chỉ chạy `clone` khi thư mục đích chưa tồn tại.

```bat
git clone --branch v0.9.16 --depth 1 https://github.com/carla-simulator/scenario_runner.git D:\scenario_runner
work\venv310\Scripts\python.exe -m pip install -r D:\scenario_runner\requirements.txt
git -C D:\scenario_runner describe --tags --exact-match HEAD
git -C D:\scenario_runner rev-parse HEAD
git -C D:\scenario_runner status --porcelain
```

**Output mong đợi:** Có `D:\scenario_runner\scenario_runner.py`; cài thành công; tag là `v0.9.16`, commit là `94ff3b8af752bad2b9d464ad5105868906aa34c0`, lệnh cuối không in gì. Không sửa source ScenarioRunner. Nếu thư mục đích đã tồn tại, kiểm tra bằng ba lệnh `git` trên; chỉ bỏ qua `clone` khi đúng version và checkout sạch. Không xóa hoặc ghi đè checkout khác.

### 3. Khai báo cấu hình — mỗi lần mở CMD

**Mục đích:** Khai báo IP server `192.168.101.64` theo yêu cầu và các đường dẫn local đã kiểm tra. Chạy toàn bộ đoạn sau trong **CMD trên máy phát triển**; tất cả đường dẫn đều nằm trên máy này.

```bat
cd /d D:\AI_In_Action\L2\real2sim-n3-09b
set "CARLA_HOST=192.168.101.64"
set "CARLA_PORT=2000"
set "CARLA_ROOT=D:\AI_In_Action\L2\real2sim-n3-09b\CARLA_Client_0.9.16"
set "SCENARIO_RUNNER_ROOT=D:\scenario_runner"
set "PYTHONPATH=%CARLA_ROOT%\PythonAPI\carla;%SCENARIO_RUNNER_ROOT%;%PYTHONPATH%"
```

| Lệnh / biến | Vị trí và ý nghĩa |
|---|---|
| `cd /d ...` | Chuyển CMD vào thư mục project trên máy phát triển |
| `CARLA_HOST` | IP server được gọi qua mạng; không phải đường dẫn local |
| `CARLA_PORT` | Port server trên máy CARLA, mặc định `2000` |
| `CARLA_ROOT` | Thư mục client trong project trên máy phát triển; không trỏ tới simulator trên máy CARLA |
| `SCENARIO_RUNNER_ROOT` | Source ScenarioRunner tại `D:\scenario_runner` trên máy phát triển |
| `%CARLA_ROOT%\PythonAPI\carla` | Mở rộng thành `D:\AI_In_Action\L2\real2sim-n3-09b\CARLA_Client_0.9.16\PythonAPI\carla`, chứa `agents` trên máy phát triển |
| `%SCENARIO_RUNNER_ROOT%` | Mở rộng thành `D:\scenario_runner` trên máy phát triển |
| `%PYTHONPATH%` ở cuối | Giữ các đường dẫn Python đã khai báo trong CMD này; có thể đang rỗng |

**Output mong đợi:** Các lệnh `set` không in output. `CARLA_ROOT` ở đây trỏ tới thư mục client trên máy phát triển, không phải thư mục simulator trên máy CARLA. Giữ cửa sổ CMD này cho các bước sau; mở CMD mới phải chạy lại B3. Không dùng `127.0.0.1` vì hai máy khác nhau.

### 4. Kiểm tra offline và kết nối

**Mục đích:** Xác nhận project chạy được và truy cập đúng server.

```bat
work\venv310\Scripts\python.exe -m pytest -q
work\venv310\Scripts\python.exe -c "import os, carla; c=carla.Client(os.environ['CARLA_HOST'], int(os.environ['CARLA_PORT'])); c.set_timeout(10.0); print('Client:', c.get_client_version()); print('Server:', c.get_server_version()); print('Map:', c.get_world().get_map().name); print('Synchronous:', c.get_world().get_settings().synchronous_mode)"
```

**Output mong đợi:** Tests pass; `Client: 0.9.16`, `Server: 0.9.16`, tên map và `Synchronous: False`. Nếu `import carla` lỗi, kiểm tra B2b; nếu timeout, kiểm tra server, IP và firewall. Chỉ tiếp tục khi kết nối thành công và đúng hai version. Offline pass chưa phải runtime pass.

### 5. Capture road profile

**Mục đích:** Đọc lane và kích thước xe thực tế từ CARLA. Với map `Town10HD_Opt`, dùng chiều dài 65 m và bản sửa capture đã tích hợp. Chạy trong CMD đã khai báo biến ở B3, dùng output chưa tồn tại:

```bat
work\venv310\Scripts\python.exe -m real2sim_carla.probe capture --host %CARLA_HOST% --port %CARLA_PORT% --length 65 --output artifacts\road-town10-65m-local-01.json
```

**Output mong đợi:** `Captured profile: artifacts\road-town10-65m-local-01.json`. File nằm tại `D:\AI_In_Action\L2\real2sim-n3-09b\artifacts\road-town10-65m-local-01.json` trên máy phát triển. World trên server phải trống; command tạm spawn xe để đo rồi destroy. Nếu `No eligible lane found`, capture chưa tìm được lane phù hợp trong các vị trí đã thử; không tiếp tục build và không thay bằng synthetic profile.

Bản sửa chuẩn hóa pitch/roll (ví dụ 360° tương đương 0°) và cho chế độ `auto` thử thêm waypoint dọc lane khi hết spawn point. Các ngưỡng hình học và footprint vẫn giữ nguyên. Kết quả pass trong handoff là evidence từ phiên chạy được cung cấp; cần chạy capture/build/run để kiểm chứng trực tiếp môi trường hiện tại. Nếu file output đã tồn tại, chọn tên mới và cập nhật input `--road` tương ứng ở B6.

### 6. Build scenario

**Mục đích:** Sinh OpenSCENARIO và validate schema.

```bat
work\venv310\Scripts\python.exe -m real2sim_carla.probe build --road artifacts\road-town10-65m-local-01.json --output artifacts\probe-real-01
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

- Dùng output mới; CLI không overwrite output có sẵn. Nếu chạy lại toàn bộ B5–B8, đổi `road-town10-65m-local-01`, `probe-real-01`, `probe-result-01` thành tên tương ứng có hậu tố `02`, cả ở input và output. Nếu chỉ chạy lại B7, giữ bundle cũ và đổi riêng output thành `artifacts\probe-result-02`.
- Không dùng `examples\road.synthetic.json` làm runtime evidence.
- Chưa có lệnh nhận nuScenes/video. Kế hoạch hiện tại đọc nuScenes metadata để lấy trajectory, không tracking từ `.mp4`; phần này chờ runtime gate thật đạt.

## C. Demo legacy: hai queue, 20 xe, 60 giây và 20 Hz

Phần này giữ để tái hiện bundle và evidence cũ. **Bản đa màu, nhiều loại xe, nhiều lane/hướng và 30 Hz nằm ở phần D.** Nếu muốn tạo lại layout legacy bằng code hiện tại, phải truyền rõ `--layout legacy_two_route --fps 20`.

Demo dùng physics, không ép xe chồng lên nhau. Xe màu **đỏ** (`intruder`) chạy quá tốc độ cắt ngang giao lộ; xe **xanh** (`ego`) phản ứng theo vị trí và tốc độ thực tế. Các xe phía sau có độ trễ phản ứng khác nhau. Camera tự đặt nhìn từ trên cao; các xe ở xa sẽ tiến vào khung hình trong lúc chạy.

Giữ CARLA mở trên map bạn muốn dùng, world trống, asynchronous; dừng các client đang spawn xe hoặc tick world. World không được có friction trigger tùy chỉnh vì ScenarioRunner sẽ thay thế chúng; demo từ chối chạy nếu phát hiện. Dùng CMD đã khai báo biến ở B3. Demo cần chuẩn bị route qua ngã tư riêng, không dùng road profile thẳng 65 m của probe. Không tự đổi map và không tự giảm số xe.

### C1. Chuẩn bị scene trên map thật

```bat
work\venv310\Scripts\python.exe -m real2sim_carla.demo prepare --host %CARLA_HOST% --port %CARLA_PORT% --layout legacy_two_route --vehicles 20 --duration 60 --fps 20 --seed 42 --output artifacts\intersection-scene-01.json
```

Lệnh tìm hai route cắt nhau trong một junction, đo bounding box và speed limit thật, kiểm tra đủ chỗ cho 20 xe rồi lưu scene. Có thể chỉ định `--junction-id N` để thử một junction cụ thể. Nếu báo `No suitable connected crossing junction`, map hoặc các route đã thử chưa đáp ứng điều kiện; chưa thể chạy demo này trên scene đó. Giữ nguyên số xe hoặc chọn map khác một cách chủ động rồi chuẩn bị lại. Không dùng fixture synthetic thay cho scene thật.

Chỉ chạy C2 và C3 sau khi C1 báo `Prepared junction ...` và tạo file scene. Nếu C1 thất bại, lỗi thiếu `scene.json` ở bước build và thiếu `manifest.json` ở bước run là hệ quả, không phải ba lỗi độc lập.

Bộ chọn route đã sửa trường hợp `junction final exit edge is disconnected or ambiguous`: bước cuối dùng chênh lệch tọa độ OpenDRIVE `s` thay cho khoảng cách XYZ đã làm tròn, và ghép các lane section liên tục trong cùng junction. Route vẫn phải có cạnh nối thật và ít nhất 10 samples bên ngoài junction ở phía ra. Thông báo thất bại hiện liệt kê số junction, route được chấp nhận, crossing candidate và tổng số lần từ chối theo từng lý do; nếu vẫn thất bại, giữ toàn bộ dòng lỗi để phân biệt lỗi topology với thiếu capacity cho 20 xe.

Trên map có các block ngắn như Town10, bộ chọn cũng hỗ trợ route rẽ liên tục và chia số xe giữa hai queue theo capacity thực tế, thay vì bắt buộc 10/10. Xe có thể chờ trước khi xuất phát để căn thời gian tiếp cận; sau đó chỉ dùng throttle/brake/steering, không ép velocity. Scene seed `42` đã chuẩn bị thành công tại junction `719` trên server `192.168.101.64`, với hai queue 12 và 8 xe.

`--seed 42` cố định các tham số được random; cùng seed không bảo đảm physics hay thứ tự collision giống hệt giữa các máy. Bỏ `--seed` để chọn seed mới và in ra console. Muốn một diễn biến khác, chạy lại bước prepare với seed và tên output mới.

### C2. Build bundle và validate XSD

```bat
work\venv310\Scripts\python.exe -m real2sim_carla.demo build --scene artifacts\intersection-scene-01.json --output artifacts\intersection-demo-01
```

Bundle có `scene.json`, `demo.xosc`, `manifest.json`. Source routes và hash được lưu trong bundle. XML cung cấp setup/controller/horizon; phải chạy bằng lệnh demo bên dưới để nạp route và policy phản ứng. Không chạy riêng file XML bằng ScenarioRunner rồi coi đó là cùng demo. Source ScenarioRunner không bị sửa.

### C3. Chạy và xem trực tiếp trên CARLA

```bat
work\venv310\Scripts\python.exe -m real2sim_carla.demo run --host %CARLA_HOST% --port %CARLA_PORT% --bundle artifacts\intersection-demo-01 --scenario-runner "%SCENARIO_RUNNER_ROOT%" --output artifacts\intersection-result-01
echo Exit code: %ERRORLEVEL%
```

Chuyển sang cửa sổ CARLA trên máy server khi console báo `Demo running`. Thời lượng mặc định là 60 giây simulation time, được pace để quan sát; máy chậm có thể chạy lâu hơn. Sau horizon có khoảng đệm ngắn để kết thúc và thu callbacks. Kết thúc hoặc lỗi sẽ cleanup xe/sensor/friction trigger do demo tạo và khôi phục weather/camera/settings.

Controller `npc_vehicle_control` điều khiển throttle/brake/steering. Xe không được teleport hay ép velocity để tạo va chạm trong lúc chạy. Run seed `42` trên Town10HD_Opt tại `192.168.101.64:2000` đã đạt evaluator; điều này không bảo đảm mọi seed đều gây tai nạn.

### C4. Xem và đánh giá lại evidence

```bat
type artifacts\intersection-result-01\report.json
work\venv310\Scripts\python.exe -m real2sim_carla.demo evaluate --run artifacts\intersection-result-01 --output artifacts\intersection-recomputed-01.json
```

- `runtime_complete`: đã quan sát đủ horizon cho mọi xe, không có runtime/clock error.
- `intrusion_observed` và `emergency_response`: có tình huống xe cắt ngang và phản ứng phanh của ego.
- `chain_collision`: có ít nhất ba xe kết nối bởi hai cặp va chạm khác nhau trong chuỗi liên quan ego sau tình huống cắt ngang.
- Evaluator đối chiếu overspeed và giảm tốc đo được, frame phát lệnh, độ gần thời gian và phản ứng xe theo sau. Mỗi cặp được tính vào chuỗi phải có collision callbacks từ cả hai xe; khoảng chờ drain là giới hạn thực dụng, không phải chứng minh không thể mất callback. Phân loại dựa trên các bằng chứng thời gian này, không phải chứng minh nhân quả vật lý tuyệt đối.
- `success`: đủ điều kiện runtime, evidence và chuỗi va chạm; exit code `0`. Không đạt thì exit code `2`; đọc `reasons` để phân biệt thiếu collision với lỗi thực thi.

Giữ toàn bộ thư mục output: `scene.json`, `states.json`, `collisions.json`, `events.json`, `runtime.json`, `runtime.log`, `report.json`. Đây là staged accident demo, không phải bài đánh giá an toàn xe tự hành hay kết quả probe compatibility. Chưa tự xuất video.

Run đã kiểm chứng nằm ở `artifacts\intersection-result-04`: 20 xe, quan sát đến 60,6 giây (gồm khoảng đệm), intrusion ở giây 8,45, tổng cộng 19 cặp xe va chạm khác nhau; chuỗi được evaluator chấp nhận gồm 6 xe qua 5 cặp. Đánh giá lại vào `artifacts\intersection-recomputed-04.json` khớp report gốc. World sau run asynchronous, không còn vehicle/walker, collision sensor hay friction trigger của demo.

Để xem lại bằng bundle đã có, chỉ cần chạy lại C3 với output mới như `artifacts\intersection-result-05`; không cần prepare/build lại. Nếu thấy cảnh báo cleanup ego actor không còn tồn tại, đối chiếu report và kiểm tra world: run04 vẫn đạt, cleanup sau đó xác nhận không còn actor của demo. Các run lỗi trước được giữ nguyên, không sửa thành pass.

### C5. Chạy lại bị output tồn tại hoặc timeout

`Output already exists` nghĩa là thư mục output đã được dùng. Kể cả run thất bại, thư mục vẫn được giữ để chứa log; chọn tên mới và giữ bundle cũ. Không cần prepare/build lại chỉ vì muốn xem lại.

Nếu `reasons` có `time-out ... waiting for the simulator` tại `get_server_version`, client chưa kết nối được CARLA server; các lý do thiếu horizon/collision/evidence là hệ quả. Trên máy chạy CARLA, kiểm tra simulator còn mở và phản hồi, khởi động lại nếu đã đóng hoặc treo, và xác nhận IP hiện tại. Sau đó kiểm tra từ CMD trên máy phát triển trước khi tạo output tiếp theo:

```bat
work\venv310\Scripts\python.exe -c "import os,carla; c=carla.Client(os.environ['CARLA_HOST'],int(os.environ['CARLA_PORT'])); c.set_timeout(5); print('Server:',c.get_server_version())"
```

Chỉ chạy C3 sau khi nhận `Server: 0.9.16`. Nếu vẫn timeout, kiểm tra IP, network và port 2000/firewall theo phần A; đổi tên output không giải quyết lỗi kết nối. Giữ nguyên Town10HD_Opt khi dùng bundle đã tạo từ map đó.

## D. Bản traffic đa màu, car/van/truck/bus, nhiều hướng và 30 Hz

Bản cập nhật theo feedback dùng mặc định **20 xe, 60 giây, 30 Hz**, cho phép chọn **20–30 xe**. Scene mới bắt buộc đủ car/van/truck/bus, ít nhất sáu màu khác trắng, bốn inbound lane thực tế và ba hướng vào giao lộ. Mỗi blueprint được đo bounding box riêng. Không tăng số xe vô hạn hay tự giảm count khi map không đủ chỗ.

### D1. Xem lại ngay bundle mới đã có

CARLA phải đang mở đúng Town10HD_Opt, world trống và asynchronous. Trong CMD tại thư mục project, chạy cấu hình đầy đủ sau (không cần activate `.venv`):

```bat
cd /d D:\AI_In_Action\L2\real2sim-n3-09b
set "CARLA_HOST=192.168.101.64"
set "CARLA_PORT=2000"
set "CARLA_ROOT=%CD%\CARLA_Client_0.9.16"
set "SCENARIO_RUNNER_ROOT=D:\scenario_runner"
set "PYTHONPATH=%CARLA_ROOT%\PythonAPI\carla;%SCENARIO_RUNNER_ROOT%;%PYTHONPATH%"
work\venv310\Scripts\python.exe -c "import os,carla; c=carla.Client(os.environ['CARLA_HOST'],int(os.environ['CARLA_PORT'])); c.set_timeout(5); print('Server:',c.get_server_version())"
```

Sau khi nhận `Server: 0.9.16`, chạy:

```bat
work\venv310\Scripts\python.exe -m real2sim_carla.demo run --host %CARLA_HOST% --port %CARLA_PORT% --bundle artifacts\intersection-diverse30-demo-02 --scenario-runner "%SCENARIO_RUNNER_ROOT%" --output artifacts\intersection-diverse30-view-01
```

Chọn output mới nếu đã tồn tại; không xóa kết quả cũ để chạy đè. Khi thấy `Demo running`, chuyển sang cửa sổ CARLA. Camera tự đặt nhìn giao lộ; xe ở xa sẽ tiến vào khung hình. Lỗi timeout cần xử lý kết nối theo C5 trước khi thử output khác.

### D2. Tạo scene và bundle mới, chọn 20 hoặc 30 xe

**Cần prepare/build một bundle mới.** Chạy lại `intersection-demo-01` vẫn là scene hai queue/Tesla cũ, không tự đổi màu hay thêm loại xe. Tại CMD đã cấu hình B3, dùng tên output chưa tồn tại:

```bat
work\venv310\Scripts\python.exe -m real2sim_carla.demo prepare --host %CARLA_HOST% --port %CARLA_PORT% --vehicles 20 --duration 60 --fps 30 --seed 42 --output artifacts\intersection-diverse30-scene-03.json
work\venv310\Scripts\python.exe -m real2sim_carla.demo build --scene artifacts\intersection-diverse30-scene-03.json --output artifacts\intersection-diverse30-demo-03
work\venv310\Scripts\python.exe -m real2sim_carla.demo run --host %CARLA_HOST% --port %CARLA_PORT% --bundle artifacts\intersection-diverse30-demo-03 --scenario-runner "%SCENARIO_RUNNER_ROOT%" --output artifacts\intersection-diverse30-result-03
```

Chỉ chạy build sau khi prepare thành công. Muốn 30 xe, thay `--vehicles 20` bằng `--vehicles 30`; vẫn cần scene/bundle/output mới. `--layout legacy_two_route --fps 20` cho phép chuẩn bị layout cũ; mặc định prepare mới là `multidirectional` và 30 Hz. Bundle cũ giữ nguyên bước thời gian đã lưu.

`--fps 30` đặt synchronous `fixed_delta_seconds=1/30` và ScenarioRunner frameRate30. Đây là tần số mô phỏng; FPS hiển thị và thời gian thực phụ thuộc GPU/CPU/server. Máy chậm có thể mất nhiều hơn 60 giây để hoàn tất 60 giây simulation time.

Ego màu xanh, intruder màu đỏ; traffic nền chia đều palette xanh lá, cam, vàng, tím, cyan và hồng thay vì trắng/xám đồng loạt. Runtime kiểm tra RGB thực tế và blueprint/category/bounding box đã spawn, lưu danh sách ở `runtime.json` trong trường `spawned_fleet`. Report có `planned_traffic` để xem số xe/category/màu/lane/hướng đã chuẩn bị; đây là mô tả scene, không tự chứng minh runtime đã hoàn thành.

Bus Fusorosa trên server này có bbox rộng khoảng 3,94 m, trong khi lane riêng lẻ rộng 3,5 m. Planner chỉ bố trí bus nơi có corridor được đo từ các lane Driving cùng chiều liền kề, lưu `corridor_points`, lane keys và `lane_offset`; không mở rộng lane giả hay dùng sidewalk/lane ngược chiều. NPC controller thực hiện lateral offset bằng steering. Xe rộng phanh trước nơi corridor thu hẹp. Full footprint và overlap tính cả offset, kể cả với xe ở lane kế bên.

Hai xe chính có hành lang tiếp cận được giữ trống khỏi body xe nền đang chờ; ego có ít nhất hai car theo sau để giữ tình huống phản ứng dây chuyền. Traffic khác vào từ nhiều lane/hướng và có activation time khác nhau. Camera nhìn bao quát giao lộ; không phải mọi xe đều nằm trong khung hình ngay từ đầu.

### D3. Kết quả đã xác minh và đánh giá lại

**Bản đã chạy kiểm chứng:** `artifacts\intersection-diverse30-demo-02`, kết quả `artifacts\intersection-diverse30-result-02\report.json`: success=true, đủ60giây ở30Hz,20xe (14car/3van/1truck/2bus),7blueprint,10màu thực tế,5inboundlanes/3hướng; chuỗi tai nạn liên quan ego gồm3xe/2cặp. Raw report đánh giá lại khớp hoàn toàn. Prepare30xe cũng đã thành công; chưa chạy đủ runtime30xe.

Xem report và đánh giá lại từ raw files, dùng output chưa tồn tại:

```bat
type artifacts\intersection-diverse30-result-02\report.json
type artifacts\intersection-diverse30-result-02\runtime.json
work\venv310\Scripts\python.exe -m real2sim_carla.demo evaluate --run artifacts\intersection-diverse30-result-02 --output artifacts\intersection-diverse30-recomputed-review-01.json
```

`report.json` ghi các gate và `success`; `runtime.json` ghi `simulation_fps`, `fixed_delta_seconds`, actual versions và danh sách `spawned_fleet`. Giữ cả `scene.json`, `states.json`, `collisions.json`, `events.json` và `runtime.log`. `planned_traffic` mô tả scene đã chuẩn bị, không tự chứng minh runtime đạt.

Bundle `intersection-demo-01` vẫn là fleet cũ, vì vậy dùng đúng `intersection-diverse30-demo-02` khi muốn xem bản feedback mới. Không cần prepare/build lại chỉ để xem lại cùng scenario. Kiểm tra offline mới nhất: **237 tests passed trên Python 3.10.22**; đây là kiểm tra riêng với live evidence nói trên.

