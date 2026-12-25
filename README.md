# مشروع القارب الهوائي ذاتي القيادة (Autonomous Airboat)

> **خطة التنفيذ المرجعية الحيّة:** راجع [EXECUTION_MASTER_PLAN.md](EXECUTION_MASTER_PLAN.md) لمتابعة المرجع الهندسي المجمّد، المعمارية، لوحة التقدم، والمراحل من Phase 0 إلى Phase 6.
> **دليل التثبيت والتشغيل السريع (ArduPilot + Gazebo Harmonic + YOLO26n):** راجع [docs/FAST_INSTALL_GUIDE.md](docs/FAST_INSTALL_GUIDE.md).

بيئة التطوير والمحاكاة باستخدام **Ubuntu 22.04** + **ROS 2 Humble** + **Gazebo Sim Harmonic** + **ArduPilot SITL (Boat)** + **MAVROS2** + **`YOLO26n`** (بديل احتياطي `YOLO11n`)، مع اعتماد **`NVIDIA Jetson Nano 4GB (JetPack 4.6)`** كحاسوب المعالجة والرؤية على القارب (تحديث هندسي بدلاً من Raspberry Pi 5).

## تسليم المشروع لأي مساعد ذكاء اصطناعي (AI Handoff)

لاستكمال العمل من حيث توقفنا عبر أي ذكاء اصطناعي (ChatGPT, Claude, Gemini, Cursor, Windsurf, Antigravity):
1. افتح [ai_handoff/MASTER_AI_PROMPT.md](ai_handoff/MASTER_AI_PROMPT.md) وانسخ البرومبت الرئيسي.
2. أرفق (أو اسمح له بقراءة) الملفات التالية:
   - [ai_handoff/PROJECT_RULES.md](ai_handoff/PROJECT_RULES.md) (القواعد الـ 8 الإلزامية)
   - [ai_handoff/PROJECT_STATE_HANDOFF.md](ai_handoff/PROJECT_STATE_HANDOFF.md) (اللقطة الحالية والخطوة التالية)
   - [EXECUTION_MASTER_PLAN.md](EXECUTION_MASTER_PLAN.md) (الخطة المرحلية وبوابات الخروج)
   - [config/airboat_params.yaml](config/airboat_params.yaml) و[config/dataset_maritime_yolo26.yaml](config/dataset_maritime_yolo26.yaml)

---

## 1. الخطوات بعد إعادة تشغيل ويندوز (تشغيل Ubuntu 22.04)

1. بعد إعادة التشغيل، افتح تطبيق **Ubuntu 22.04** من قائمة ابدأ، وانتظر ثوانٍ لإعداد اسم المستخدم وكلمة المرور داخل Linux.
2. داخل طرفية **Ubuntu 22.04**، انتقل إلى مجلد المشروع ونفّذ التثبيت الآلي:
   ```bash
   cd /mnt/c/Users/amjda/Desktop/boat
   bash scripts/01_setup_ubuntu_stack.sh
   ```
3. حدّث متغيرات البيئة ثم تحقّق من نجاح التثبيت:
   ```bash
   source ~/.bashrc
   bash scripts/03_verify_environment.sh
   ```
4. شغّل **المرحلة 1 (ArduPilot SITL - Boat Mode - Differential Thrust)**:
   - إذا كانت الـ ESCs تدعم **الدفع الأمامي والعكسي (Bidirectional)**:
     ```bash
     bash scripts/02_run_sitl_phase1.sh --mode bidir
     ```
   - إذا كانت الـ ESCs تدعم **الدفع الأمامي فقط (Unidirectional)**:
     ```bash
     bash scripts/02_run_sitl_phase1.sh --mode unidir
     ```

> **تنبيه أمان:** تم ضبط `ARMING_CHECK 0` داخل ملفات `.parm` لأغراض **SITL فقط**. يجب إعادة ضبط `ARMING_CHECK 1` على العتاد الحقيقي (Pixhawk) قبل أي اختبار ميداني.

---

## 2. أوامر اختبار المرحلة 1 داخل MAVProxy

بعد فتح نافذة **MAVProxy / Console / Map** جرّب الأوامر بالترتيب التالي:

```text
mode manual
arm throttle
rc 3 1600      # دفع للأمام
rc 1 1650      # انعطاف يمين/يسار (راقب تغيّر SERVO1 و SERVO3)
mode guided    # انقر بالزر الأيمن على الخريطة -> Fly to لاختبار الملاحة
mode hold      # إيقاف القارب
```

### التحقق من مخرجات الدفع التفاضلي (Differential Thrust)
- `SERVO1_FUNCTION = 73` (`ThrottleLeft` — المحرك الأيسر).
- `SERVO3_FUNCTION = 74` (`ThrottleRight` — المحرك الأيمن).
- عند الأمر **بالانعطاف يساراً** (عكس عقارب الساعة CCW حول `+Z`): يجب أن يكون دفع `SERVO3` (الأيمن) **أكبر** من `SERVO1` (الأيسر).
- عند الأمر **بالانعطاف يميناً**: يجب أن يكون دفع `SERVO1` (الأيسر) **أكبر** من `SERVO3` (الأيمن).
- عند التقدم **بخـط مستقيم**: يكون الدفع متساوياً بين `SERVO1` و`SERVO3`.

---

## 3. اتفاقية الواجهة الموحدة بين الفريق الأول والفريق الثاني

يجب توحيد العناصر التالية قبل دمج نموذج SolidWorks النهائي مع منظومة التحكم:

| العنصر | المواصفة الموحدة |
| :--- | :--- |
| **نظام الإحداثيات (`base_link`)** | FLU: `+X` للأمام، `+Y` لليسار، `+Z` للأعلى (والعالم ENU). |
| **مواصفات SolidWorks المطلوبة** | الكتلة الكلية (`kg`)، إحداثيات مركز الثقل `(x, y, z)` (`m`)، مصفوفة القصور الذاتي `Ixx, Iyy, Izz` (`kg*m^2`)، إحداثيات المحركين (`m`)، أقصى قوة دفع لكل محرك (`N`). |
| **أسماء المفاصل في SDF** | `left_prop_joint` (مربوط بـ `SERVO1` = `ThrottleLeft`) و`right_prop_joint` (مربوط بـ `SERVO3` = `ThrottleRight`). |
| **نوع الـ ESCs** | توثيق هل الـ ESCs `bidir` (`1100–1500–1900 us`) أم `unidir` (`1000–2000 us`). |
| **مواضيع ROS 2** | الكاميرا: `/airboat/camera/image_raw` و`/airboat/camera/camera_info`؛ الحالة: `/mavros/local_position/odom`؛ أمر السرعة: `/mavros/setpoint_velocity/cmd_vel_unstamped`؛ الكشوفات: `/airboat/detections`. |

---

## 4. ملفات المشروع الحالية
- **الحسابات والتقرير:**
  - [calculations/airboat_engineering_calc.py](calculations/airboat_engineering_calc.py): سكربت Pure Python للتحقق من جميع المعادلات (`11/11 PASS`).
  - [docs/CALCULATIONS_AND_VALIDATION.md](docs/CALCULATIONS_AND_VALIDATION.md): مرجع الحسابات الهندسية ومصفوفة حساسية Jetson Nano 4GB.
  - [docs/PROJECT_TECHNICAL_REPORT.md](docs/PROJECT_TECHNICAL_REPORT.md): التقرير الفني وحالة المشروع (`ECO-001` و`ECO-002`).
- **حزمة التسليم لأي ذكاء اصطناعي:**
  - [ai_handoff/MASTER_AI_PROMPT.md](ai_handoff/MASTER_AI_PROMPT.md): البرومبت الرئيسي الجاهز للنسخ.
  - [ai_handoff/PROJECT_RULES.md](ai_handoff/PROJECT_RULES.md): القواعد الهندسية الـ 8 الإلزامية.
  - [ai_handoff/PROJECT_STATE_HANDOFF.md](ai_handoff/PROJECT_STATE_HANDOFF.md): حالة المشروع وجرد الملفات والخطوة التالية.
- **الإعدادات والبارامترات:**
  - [config/airboat_params.yaml](config/airboat_params.yaml): مصدر الحقيقة الموحد للمشروع.
  - [config/dataset_maritime_yolo26.yaml](config/dataset_maritime_yolo26.yaml): إعداد تدريب **`YOLO26n`** للفئات السبع البحرية.
  - [config/airboat_bidir.parm](config/airboat_bidir.parm): بارامترات القارب لـ ESCs ثنائية الاتجاه.
  - [config/airboat_unidir.parm](config/airboat_unidir.parm): بارامترات القارب لـ ESCs أحادية الاتجاه (أمامية فقط — `T-Motor AIR 40A`).
- **السكربتات:**
  - [scripts/01_setup_ubuntu_stack.sh](scripts/01_setup_ubuntu_stack.sh): تثبيت شامل لـ ROS 2 Humble + Gazebo Harmonic + ArduPilot SITL + `ardupilot_gazebo` + Python YOLO.
  - [scripts/02_run_sitl_phase1.sh](scripts/02_run_sitl_phase1.sh): تشغيل المرحلة 1 (`--mode unidir|bidir` مع خيار `--gazebo`).
  - [scripts/03_verify_environment.sh](scripts/03_verify_environment.sh): فحص تلقائي شامل للبيئة (`[PASS]/[FAIL]`).
  - [scripts/07_install_ardupilot_fast.sh](scripts/07_install_ardupilot_fast.sh): تثبيت سريع لـ ArduPilot Rover/Boat SITL (بدون حزمة ARM + `ccache` + `empy==3.3.4`).
  - [scripts/08_install_gz_harmonic_and_ros.sh](scripts/08_install_gz_harmonic_and_ros.sh): تثبيت Gazebo Harmonic + MAVROS2 + `ardupilot_gazebo` + بناء `~/airboat_ws` (`--replace-gazebo11`).
  - [scripts/09_install_yolo26_cpu_fast.sh](scripts/09_install_yolo26_cpu_fast.sh): تثبيت سريع لـ `YOLO26n` (كشف تلقائي CPU داخل VM / CUDA عند وجود GPU).
  - [scripts/10_run_fast_stack.sh](scripts/10_run_fast_stack.sh): مشغّل سريع موحّد (`--sitl-only` / `--sim-headless` / `--sim-gui`).

> **Note:** The large Arabic engineering study PDF (4.2 MB) is kept locally and excluded from Git tracking due to upload size constraints.

> **Note:** Both local PDF documents (Doc1222.pdf and the 4.2 MB Arabic engineering study PDF) are kept locally due to upload limits. All 73 ROS 2, Gazebo, config, calculation, test, script, and Markdown documentation files are included.
