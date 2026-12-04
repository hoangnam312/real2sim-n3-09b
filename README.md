# Real2Sim N3-09B

Project: `D:\AI_In_Action\L2\real2sim-n3-09b`

**Trạng thái 04/12/2026: demo giao lộ đa loại xe đã chạy thành công trên Town10HD_Opt với 20 xe, 60 giây và 30 Hz. Probe compatibility hai xe/5 giây vẫn giữ nguyên. Chưa triển khai web app hay Tasks 2–8.**

Mục tiêu sau runtime gate: web app local đọc nuScenes, preview 2D, sinh speed/gap variants, export OpenSCENARIO và import CARLA logs. Kế hoạch và spec nằm trong `docs/superpowers`.

## Xem lại bản demo mới nhất

Trong CMD, giữ CARLA mở ở Town10HD_Opt với world trống, asynchronous:

```bat
cd /d D:\AI_In_Action\L2\real2sim-n3-09b
set "CARLA_HOST=192.168.101.64"
set "CARLA_PORT=2000"
set "CARLA_ROOT=%CD%\CARLA_Client_0.9.16"
set "SCENARIO_RUNNER_ROOT=D:\scenario_runner"
set "PYTHONPATH=%CARLA_ROOT%\PythonAPI\carla;%SCENARIO_RUNNER_ROOT%;%PYTHONPATH%"
work\venv310\Scripts\python.exe -m real2sim_carla.demo run --host %CARLA_HOST% --port %CARLA_PORT% --bundle artifacts\intersection-diverse30-demo-02 --scenario-runner "%SCENARIO_RUNNER_ROOT%" --output artifacts\intersection-diverse30-view-01
```

Chọn output mới nếu đã tồn tại. Khi thấy `Demo running`, chuyển sang cửa sổ CARLA; camera tự đặt. Bản này có **14 car, 3 van, 1 truck, 2 bus**, 7 blueprint, 10 màu thực tế, 5 inbound lane từ 3 hướng. Run đã đạt `success: true`, chuỗi liên quan ego gồm 3 xe/2 cặp; [report](artifacts/intersection-diverse30-result-02/report.json). 30 Hz là bước mô phỏng, không bảo đảm FPS hiển thị thực tế.

Để tạo scene mới hoặc chọn 30 xe, theo [phần D của hướng dẫn chạy](docs/huong-dan-chay.md#d-bản-traffic-đa-màu-carvantruckbus-nhiều-hướng-và-30-hz). Mặc định prepare mới là 20 xe, tối đa 30, 60 giây, 30 Hz. Prepare 30 xe đã thành công; full runtime 30 xe chưa được xác minh. Bundle `intersection-demo-01` là bản hai queue/Tesla 20 Hz cũ và vẫn được giữ để tái hiện evidence trước đó.

Kiểm chứng mới nhất: **237 tests passed trên Python 3.10.22**, report đánh giá lại từ raw files khớp hoàn toàn. Xem [implementation status](docs/implementation-status.md) để phân biệt evidence mới và lịch sử.

## Đã có trong probe kit

- Probe hai xe: 5 m/s, bumper gap 20 m, 5 giây, reference 20 Hz.
- Export OpenSCENARIO XML 1.0 và validate bằng XSD ASAM đi kèm ScenarioRunner v0.9.16.
- Capture lane và blueprint bounding box từ máy CARLA; kiểm tra footprint và bbox offset.
- Runner dùng built-in `simple_vehicle_control`; không sửa ScenarioRunner, không dùng autopilot/custom replay.
- Thu frame snapshots bằng callback; ScenarioRunner là tick owner duy nhất. Act có simulation budget 6 giây, kèm wall-clock stop request độc lập 60 giây; CARLA RPC timeout 10 giây.
- Lấy time origin từ ACTION START marker và measured GameTime/world-time/frame anchor của ScenarioRunner, không fit trajectory để giảm error.
- Kiểm tra hash, actor mapping, version, clock, coverage, ADE, final error và travelled distance.
- Synthetic profile/log không được chấp nhận làm evidence đạt runtime gate.
- Runtime failure vẫn tạo `run.json`, `compatibility.json`, `runtime.log` và `results.zip`.

## Máy phát triển: kiểm tra offline

Offline suite đã được chạy bằng Python 3.10.22 và Python 3.14.10. `.venv` hiện tại dùng 3.14.10; môi trường 3.10 riêng phục vụ verification nằm trong `work\venv310`. Điều này không thay thế kiểm chứng runtime trên máy CARLA.

Mở CMD:

```bat
cd /d D:\AI_In_Action\L2\real2sim-n3-09b
.venv\Scripts\python.exe -m pytest -q
.venv\Scripts\python.exe -m real2sim_carla.probe build --road examples\road.synthetic.json --output artifacts\synthetic-probe
```

`road.synthetic.json` chỉ phục vụ kiểm tra offline. Tọa độ và kích thước trong file là fixture minh họa, không phải dữ liệu capture từ Town01. Không gửi scenario đó như một kịch bản đã được xác thực trên CARLA.

Các command không overwrite thư mục/file output đã tồn tại. Dùng một output path mới cho mỗi lần chạy.

## Máy CARLA: chuẩn bị môi trường

Target bắt buộc: **CARLA server 0.9.16, CARLA Python API 0.9.16 và unmodified ScenarioRunner git tag v0.9.16**, official release commit `94ff3b8af752bad2b9d464ad5105868906aa34c0`. Full map identifier phải trùng road profile; chỉ trùng tên cuối chưa đủ.

Dùng Python environment mà CARLA/ScenarioRunner đã chạy được. Ví dụ bên dưới giả định environment đó là `.venv` trong project. Nếu đang dùng environment khác, thay đường dẫn interpreter tương ứng.

Trong CMD tại bản copy project trên máy CARLA:

```bat
set "CARLA_ROOT=D:\CARLA_0.9.16"
set "SCENARIO_RUNNER_ROOT=D:\scenario_runner"
set "PYTHONPATH=%CARLA_ROOT%\PythonAPI\carla;%SCENARIO_RUNNER_ROOT%;%PYTHONPATH%"
.venv\Scripts\python.exe -m pip install -e .
git -C "%SCENARIO_RUNNER_ROOT%" describe --tags --exact-match HEAD
```

Lệnh git phải trả về `v0.9.16`. Không đổi version hoặc sửa checkout đang dùng cho công việc khác; có thể tạo checkout riêng:

```bat
git clone --branch v0.9.16 --depth 1 https://github.com/carla-simulator/scenario_runner.git D:\scenario_runner
```

Nếu tạo environment mới, dùng Python phù hợp với CARLA wheel của máy đích, cài CARLA Python API 0.9.16 và requirements chính thức của ScenarioRunner. Probe kit không tự cài hay chỉnh sửa CARLA/ScenarioRunner. Hướng dẫn chính thức: https://github.com/carla-simulator/scenario_runner/tree/v0.9.16

Khởi chạy CARLA ở terminal riêng. Dùng world trống, asynchronous, không có script khác tick world hoặc spawn traffic. Các helper chỉ cleanup actor do chúng tạo; không xóa traffic có sẵn.

## Bước A: capture road profile trên máy CARLA

```bat
.venv\Scripts\python.exe -m real2sim_carla.probe capture --output artifacts\road.carla.json
```

Command tìm lane khoảng 75 m không có junction, heading thay đổi tối đa 5°. Chế độ `auto` thử spawn point trước, sau đó thử thêm waypoint dọc lane cách nhau khoảng 5 m nếu chưa tìm được profile hợp lệ. Pitch/roll được chuẩn hóa modulo 360 trước khi kiểm tra ngưỡng 5°; giá trị không hữu hạn bị từ chối. Mọi ứng viên vẫn phải qua kiểm tra junction, heading, lane-ID và footprint.

Nó tạm spawn từng blueprint để đo bounding box rồi destroy actor đo. `--spawn-index N` chỉ thử spawn point cụ thể; `--length 100` thử đoạn dài hơn. Với Town10HD_Opt, dùng `--length 65` theo capture thành công trong handoff; 75 m chưa tìm được trong các vị trí đã thử. Không tự load map khác.

Lệnh cho Town10HD_Opt trong CMD đã khai báo `CARLA_HOST` và `CARLA_PORT` theo [hướng dẫn chạy](docs/huong-dan-chay.md):

```bat
work\venv310\Scripts\python.exe -m real2sim_carla.probe capture --host %CARLA_HOST% --port %CARLA_PORT% --length 65 --output artifacts\road-town10-65m-local-01.json
```

Dùng output chưa tồn tại và truyền file này vào `build --road` khi theo luồng Town10HD_Opt.

Nếu không tìm được lane phù hợp, thử map có đoạn thẳng dài hơn, rồi capture lại bằng output path mới. Auto selection có thể từ chối map quá cong hoặc quá nhiều junction; đây là giới hạn của MVP.

## Bước B: build probe trên CPU

Chuyển `road.carla.json` về máy phát triển và chạy:

```bat
.venv\Scripts\python.exe -m real2sim_carla.probe build --road artifacts\road.carla.json --output artifacts\probe-real
```

Có thể chạy lệnh build ngay trên máy CARLA để giảm vòng chuyển file. Thư mục `probe-real` chứa manifest, profile, reference và `.xosc`; không chứa absolute path của máy phát triển.

## Bước C: chạy probe trên máy CARLA

Chuyển cả thư mục `probe-real` sang máy CARLA có cài probe kit. Giữ world ở đúng map đã capture:

```bat
.venv\Scripts\python.exe -m real2sim_carla.probe run --bundle artifacts\probe-real --scenario-runner "%SCENARIO_RUNNER_ROOT%" --output artifacts\probe-result
```

Exit code `0`: gate pass. Exit code `2`: gate chưa đạt hoặc command lỗi. Xem `compatibility.json` và `runtime.log`.

Chỉ có build/schema pass chưa được tính là runtime pass. Gate yêu cầu cả hai actor có coverage >=95%, **quan sát được cả t=0 và t=5**, ADE <=1 m, tới cuối trajectory trong tolerance, không initial overlap/off-road, đúng clock 20 Hz và đúng target versions. Terminal behavior tree phải là SUCCESS. Controller đang được thử là built-in `simple_vehicle_control`, waypoint threshold 0.2 m, không obstacle/traffic-light response; đây là replay probe, chưa phải kiểm thử xe tự hành.

## Bước D: trả kết quả và đánh giá lại trên CPU

Gửi lại `probe-result\results.zip` cùng thư mục probe đã chạy. Giải nén results ZIP thành thư mục riêng rồi chạy:

```bat
.venv\Scripts\python.exe -m real2sim_carla.probe evaluate --bundle artifacts\probe-real --run artifacts\probe-result\run.json --output artifacts\recomputed-report.json
```

Giữ raw `run.json`; không chỉ gửi ảnh hoặc summary. Khi gate thật đạt, ghi controller config và evidence vào repository trước khi tiếp tục Task 2.

## Cài probe kit trong một bản checkout mới

```bat
py -3.10 -m venv .venv
mkdir work\tmp
set "TEMP=%CD%\work\tmp"
set "TMP=%TEMP%"
.venv\Scripts\python.exe -m pip install -e ".[dev]"
```

`py -3.10` yêu cầu Python 3.10 đã được cài. TEMP/TMP ngắn tránh lỗi Windows long-path trong build wheel. Không đổi Python environment đã hoạt động của CARLA mà chưa kiểm tra compatibility.

## Chưa có evidence

- Chưa có full runtime 30 xe hoặc kết quả cho mọi map/seed; live demo mới nhất chỉ xác nhận 20 xe trên Town10HD_Opt, seed 42.
- Chưa có nuScenes experiments, web UI, batch variants hoặc video được ghi tự động.
- Demo tai nạn và probe compatibility có contracts/evaluator riêng; không dùng một kết quả để thay thế cho kết quả còn lại, không dùng synthetic fixtures làm runtime evidence.
