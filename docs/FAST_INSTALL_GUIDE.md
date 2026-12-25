# دليل التثبيت والتشغيل السريع — ArduPilot + Gazebo Harmonic + ROS 2 + YOLO26n

هذا الدليل مخصّص لبيئتك الحالية **المتصلة والمشتركة بالفعل داخل VirtualBox** (`D:\gazebo_vm`، حيث مجلد المشروع مربوط على المسار **`/mnt/boat`**)، ومصمم ليُثبّت كل ما تحتاجه بأقل حجم تنزيل وأسرع وقت ممكن دون تعارض حزم.

---

## 1. الحالة الفعلية داخل بيئتك الآن (بناءً على فحص `logs/vm_report.txt` و`vm_jobs/001_probe.log`)

| المكوّن | الحالة الحالية في الآلة الافتراضية | المطلوب |
| :--- | :--- | :--- |
| نظام التشغيل | ✅ **Ubuntu 22.04.4 LTS (`jammy`)** — `49 GB` مساحة حرة | جاهز |
| `ROS 2 Humble` + `cv_bridge` | ✅ **مثبّت** (`ros-humble-desktop`) | جاهز |
| `OpenCV` (`cv2 4.5.4`) | ✅ **مثبّت** | جاهز |
| `Gazebo Classic 11` | ⚠️ **مثبّت حالياً** (يتعارض على `/usr/bin/gz` مع Harmonic) | يُزال عند الترقية إلى `gz-harmonic` (بعد Snapshot) |
| **`ArduPilot SITL (Rover/Boat)`** | ❌ غير مثبّت | **الخطوة 1** (`07_install_ardupilot_fast.sh`) |
| **`MAVProxy` + `pymavlink` + `pyserial`** | ❌ غير مثبّت | **الخطوة 1** (ضمن نفس السكربت) |
| **`Gazebo Harmonic` + `ros-humble-ros-gzharmonic`** | ❌ غير مثبّت | **الخطوة 2** (`08_install_gz_harmonic_and_ros.sh`) |
| **`MAVROS2` + `vision_msgs` + `robot_localization`** | ❌ غير مثبّت | **الخطوة 2** (ضمن نفس السكربت) |
| **`ardupilot_gazebo` (`libArduPilotPlugin.so`)** | ❌ غير مثبّت | **الخطوة 2** (ضمن نفس السكربت) |
| **`YOLO26n` (`PyTorch` + `ultralytics`)** | ❌ غير مثبّت | **الخطوة 3** (`09_install_yolo26_cpu_fast.sh`) |

---

## 2. تحسينات السرعة الخمسة المدمجة في السكربتات الجديدة

1. **تجاوز حزمة الميكروكنترولر `gcc-arm-none-eabi` (~`600 MB`):** نثبّت أدوات **x86_64 SITL فقط** مع `--depth 1` و`ccache` وتثبيت `empy==3.3.4` لمنع فشل `waf` — يخفض تثبيت ArduPilot من ~45 دقيقة إلى **~6–10 دقائق**.
2. **نسخة `PyTorch CPU-only` تلقائياً داخل VirtualBox:** السكربت يفحص وجود GPU؛ إذا لم يوجد كرت NVIDIA داخل الآلة يثبّت نسخة المعالج (~`180 MB` بدلاً من `2.5 GB` CUDA) — يوفّر **~2.3 GB** من التنزيل.
3. **بناء ROS 2 بخيار `--symlink-install`:** أي تعديل في ملفات Python أو SDF أو YAML يظهر فوراً دون إعادة بناء الحزم.
4. **وضع `--sim-headless` داخل VirtualBox:** تشغيل فيزياء Gazebo Harmonic بدون واجهة رسومية ثقيلة يسرّع المحاكاة **5–10×** داخل الآلة الافتراضية.
5. **إغلاق تسجيل الشاشة في VirtualBox:** أزل علامة `Enable Recording` من `Settings -> Display -> Recording` لتخفيف الضغط على المعالج والقرص.

> [!CAUTION]
> **قبل تنفيذ الخطوة 2 (إزالة Gazebo 11):** خذ **Snapshot** للآلة الافتراضية من قائمة VirtualBox لحفظ مشاريع TurtleBot3 القديمة إذا احتجت الرجوع إليها مستقبلاً.

> [!IMPORTANT]
> **قاعدة توافق إلزامية:** لا تثبّت أبداً `ros-humble-ros-gz` أو `ros-humble-desktop-full` لأنها تجلب `Gazebo Fortress` وتُفسد التوافق مع `Gazebo Harmonic`.

---

## 3. خطوات التثبيت والتشغيل بالتفصيل (انسخ والصق داخل طرفية Ubuntu بالترتيب)

### الخطوة 0 — تحضير سريع داخل VirtualBox (30 ثانية)
1. من نافذة VirtualBox الرئيسية (خارج Ubuntu):
   - خذ لقطة: **`Machine -> Take Snapshot...`** وسمّها `before_ardupilot_harmonic`.
   - أطفئ التسجيل إن كان يعمل: **`Settings -> Display -> Recording`** ← أزل علامة `Enable Recording`.
2. افتح طرفية (`Terminal`) داخل Ubuntu بحسابك العادي (**ليس `root`**).

---

### الخطوة 1 — تثبيت وتشغيل `ArduPilot SITL (Boat)` (~6–10 دقائق)
```bash
bash /mnt/boat/scripts/07_install_ardupilot_fast.sh
source ~/.bashrc
```
**اختبار فوري للمرحلة 1 (دون انتظار Gazebo):**
```bash
bash /mnt/boat/scripts/10_run_fast_stack.sh --sitl-only --mode unidir
```
*(يُشغّل القارب بدفع أمامي فقط مطابق لـ **`T-Motor AIR 40A`**؛ أو مرّر `--mode bidir` لاختبار العكس).*

**أوامر التجربة داخل نافذة `MAVProxy`:**
```text
mode manual
arm throttle
rc 3 1600      # دفع للأمام (راقب SERVO1 الأيسر و SERVO3 الأيمن)
rc 1 1650      # انعطاف (يجب أن يختلف الدفع بين SERVO1 و SERVO3)
mode guided    # انقر بالزر الأيمن على الخريطة -> Fly to
mode hold      # إيقاف القارب
```
- **معيار النجاح:** `SERVO1_FUNCTION = 73` (`ThrottleLeft`) و`SERVO3_FUNCTION = 74` (`ThrottleRight`) يتغيران بشكل صحيح، والقارب يتحرك على الخريطة في `MANUAL / GUIDED / HOLD`.

---

### الخطوة 2 — تثبيت `Gazebo Harmonic` + `MAVROS2` + `ardupilot_gazebo` + بناء `airboat_ws` (~8–12 دقيقة)
> تأكد أنك أخذت **Snapshot** في الخطوة 0 أولاً لأن هذا الأمر يزيل `Gazebo Classic 11` لتجنب تعارض `/usr/bin/gz`.

```bash
bash /mnt/boat/scripts/08_install_gz_harmonic_and_ros.sh --replace-gazebo11
source ~/.bashrc
```
*(ملاحظة: إذا شغّلت السكربت بدون `--replace-gazebo11` ووجد Gazebo 11 سيتوقف بأمان ويذكّرك بأخذ Snapshot).*

**اختبار تشغيل القارب في عالم شتاء الحديدة (`Gazebo Harmonic`):**
- **الوضع السريع بدون واجهة (موصى به داخل VirtualBox):**
  ```bash
  bash /mnt/boat/scripts/10_run_fast_stack.sh --sim-headless --model airboat
  ```
- **الوضع المرئي (مع واجهة 3D):**
  ```bash
  bash /mnt/boat/scripts/10_run_fast_stack.sh --sim-gui --model airboat
  ```
- **خيارات النماذج المتاحة (`--model`):**
  - `airboat` (افتراضي: دفع أمامي فقط `unidir` + كاميرا `SIYI ZR10`)
  - `airboat_bidir` (دفع أمامي وخلفي `bidir`)
  - `airboat_lidar` (مع `2D LiDAR` لوضع `lidar_fusion`)
  - `airboat_bidir_lidar`

---

### الخطوة 3 — تثبيت `YOLO26n` بسرعة (~2–3 دقائق)
```bash
bash /mnt/boat/scripts/09_install_yolo26_cpu_fast.sh
```
سيختار تلقائياً `PyTorch CPU-only` داخل VirtualBox (~`180 MB`)، أو `CUDA` تلقائياً إذا نُقِل لاحقاً إلى Dual Boot أو WSL2 بكرت NVIDIA.

---

### الخطوة 4 — الفحص النهائي الشامل
```bash
bash /mnt/boat/scripts/03_verify_environment.sh
```
المتوقع: جميع البنود **`[PASS]`** ما عدا بند GPU داخل VirtualBox (طبيعي لأن VirtualBox لا يمرر كرت `Quadro P1000` للـ CUDA).

---

## 4. متى تنتقل إلى كرت الشاشة الحقيقي (`NVIDIA Quadro P1000`)؟
- **حالياً داخل VirtualBox:** ممتاز ومريح لتثبيت **ArduPilot SITL + ROS 2 + التحكم والملاحة + Gazebo `headless`**.
- **لاحقاً عند تشغيل الكاميرا + الأمواج ثلاثية الأبعاد + تدريب/استدلال `YOLO26n` بسرعة عالية:** استخدم **Ubuntu 22.04 Dual Boot** أو **WSL2** على نفس الجهاز للاستفادة من كرت **`NVIDIA Quadro P1000 (4 GB VRAM)`** (وستعيد استخدام نفس السكربتات `07 / 08 / 09 / 10` كما هي!).

---

## 5. مرجع سريع للسكربتات
| السكربت | الوظيفة |
| :--- | :--- |
| [scripts/07_install_ardupilot_fast.sh](../scripts/07_install_ardupilot_fast.sh) | تثبيت وبناء ArduPilot Rover/Boat SITL سريعاً بدون حزمة ARM |
| [scripts/08_install_gz_harmonic_and_ros.sh](../scripts/08_install_gz_harmonic_and_ros.sh) | استبدال Gazebo 11 (بموافقة صريحة) + تثبيت Harmonic + MAVROS2 + `ardupilot_gazebo` + بناء `airboat_ws` |
| [scripts/09_install_yolo26_cpu_fast.sh](../scripts/09_install_yolo26_cpu_fast.sh) | تثبيت PyTorch + Ultralytics (تلقائي CPU داخل VM / CUDA عند وجود GPU) |
| [scripts/10_run_fast_stack.sh](../scripts/10_run_fast_stack.sh) | مشغّل سريع موحّد (`--sitl-only` / `--sim-headless` / `--sim-gui`) |
| [scripts/03_verify_environment.sh](../scripts/03_verify_environment.sh) | فحص جاهزية جميع المكونات `[PASS]/[FAIL]` |
