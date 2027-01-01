# تشغيل مشروع YouBot

افتح أربع طرفيات Bash على الجهاز الحالي. نفّذ الخطوات بالترتيب واترك كل طرفية مفتوحة أثناء التشغيل. النسخة الحالية جاهزة للتشغيل دون إعادة بناء.

## 1. فتح المحاكاة

في الطرفية الأولى، انتقل إلى مجلد المشروع وافتح عالم الروبوتين في Webots.

```bash
cd ~/youbot
webots webots/worlds/webotsProject.wbt
```

اضغط ▶ إذا كانت المحاكاة متوقفة. قد ينتظر Webots اتصال المتحكّمين حتى تنفّذ الخطوة التالية.

## 2. ربط الروبوتين بـ ROS 2

في الطرفية الثانية، نفّذ الأوامر التالية.

```bash
cd ~/youbot
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export PYTHONPATH="$PWD/build/youbot_control/build/lib:$PYTHONPATH"
export WEBOTS_HOME=/usr/local/webots
ros2 launch youbot_control robot1_launch.py
```

| الأمر | مهمته |
|---|---|
| `cd ~/youbot` | يفتح مجلد المشروع حتى تعمل المسارات النسبية. |
| `source /opt/ros/jazzy/setup.bash` | يفعّل أوامر ومكتبات ROS 2 Jazzy في الطرفية الحالية. |
| `source install/setup.bash` | يعرّف ROS على حزمة `youbot_control` وأوامرها. |
| `export PYTHONPATH=…` | يعطي الأولوية لملفات Python الحالية في `build`. |
| `export WEBOTS_HOME=…` | يحدّد مكان تثبيت Webots على الجهاز. |
| `ros2 launch …` | يشغّل متحكّمي `robot1` و`robot2` معاً ويربطهما بالمحاكاة. |

انتظر ظهور `YouBot mobile base and arm controller ready` لكل روبوت.

## 3. تشغيل قارئ الألوان

في الطرفية الثالثة، كرّر تهيئة البيئة ثم شغّل قارئ كاميرا الروبوت الأول.

```bash
cd ~/youbot
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export PYTHONPATH="$PWD/build/youbot_control/build/lib:$PYTHONPATH"
ros2 run youbot_control color_reader
```

انتظر ظهور `Color Reader Node started.` ثم انتقل للخطوة الرابعة. قد تظهر تحذيرات عن الألوان قبل وصول الروبوت إلى موضع القراءة. ينشر القارئ ترتيب الالتقاط والتسليم على `/robot1/color_sequence` عندما يقرأ الرقع الثماني ويتحقق منها.

## 4. تشغيل المهمة الكاملة

في الطرفية الرابعة، نفّذ الأوامر التالية مرة واحدة للمكعبات الأربعة.

```bash
cd ~/youbot
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export PYTHONPATH="$PWD/build/youbot_control/build/lib:$PYTHONPATH"
ros2 run youbot_control full_mission
```

يتوجّه الروبوت الأول إلى موضع القراءة ويحفظ ترتيب الألوان مرة واحدة. بعدها يشغّل `full_mission` المراحل التالية تلقائياً لكل مكعب.

| المرحلة | مهمتها |
|---|---|
| `handoff_mission` | يحدّد الروبوت الأول موقع المكعب المطلوب بالكاميرا ويلتقطه ويحمله إلى المنصة. |
| `handoff_r1_r2 --cross` | يستلم الروبوت الثاني المكعب، ثم يعبر الأول الخط فارغاً. |
| `handoff_r2_r1` | يعيد الروبوت الثاني المكعب إلى الأول في النصف الآخر. |
| `finish_handoff` | يرفع الثاني ذراعه ويؤكّد ابتعادها، ثم يتحرّك الأول بالمكعب. |
| `deliver_cube` | يضع الأول المكعب في الوجهة المطلوبة ويعود. يمسح ألوان الوجهات في الدورة الأولى ويستخدم المواقع المحفوظة في الدورات التالية. |

تظهر رسالة `MISSION SUCCESS` بعد إتمام المكعبات الأربعة.

## مراقبة التواصل اختياريًا

لمتابعة رسائل التسليم، افتح طرفيتين إضافيتين قبل الخطوة الرابعة. انسخ كل مجموعة أوامر في طرفية مستقلة.

**رسائل الروبوت الأول إلى الروبوت الثاني**

```bash
cd ~/youbot
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 topic echo /robot1/handoff_status std_msgs/msg/String
```

**رسائل الروبوت الثاني إلى الروبوت الأول**

```bash
cd ~/youbot
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 topic echo /robot2/handoff_status std_msgs/msg/String
```

حدّدنا نوع الرسالة `std_msgs/msg/String` حتى يبدأ الاستماع قبل ظهور الناشر. اترك الطرفيتين مفتوحتين حتى لو بقيتا فارغتين أثناء قراءة الألوان والتقاط المكعب. تظهر الرسائل خلال مراحل التسليم فقط.

عند التسليم، يرسل المستلم `CUBE_GRASPED` بعد تأكيد الإمساك، ثم يفتح المرسِل قبضته ويرسل `CUBE_RELEASED`.

## إيقاف التجربة وإعادتها

لإيقاف المهمة أثناء التنفيذ، اضغط `Ctrl+C` في الطرفية الرابعة. أوقف قارئ الألوان ثم المتحكّمين بالطريقة نفسها. لتكرار التجربة من البداية، أعد تحميل العالم في Webots دون حفظ وضعية الروبوتين الحالية، ثم كرّر الخطوات من 2 إلى 4.
