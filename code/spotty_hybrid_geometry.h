#pragma once
/* ===========================================================================
 * ГЕОМЕТРИЯ ГИБРИДНОЙ РАМЫ: корпус Nova SM3 v5.2b + ноги robjk (thing:4937631)
 * на базе SpotMicroESP32 (Kubina).  Составлено 2026-11-13.
 *
 * ЭТОТ ФАЙЛ НИКУДА НЕ ПОДКЛЮЧЁН. Текущая собака ходит на старой раме и на
 * числах из gait_test.ino; подмена их этими числами сломает походку.
 * Подключать только после пересборки на новую раму.
 *
 * СТАТУС ВСЕХ ЧИСЕЛ — КАНДИДАТЫ ПО CAD, НЕ ЗАМЕРЫ. Источники:
 *   корпус — авторская STEP-сборка Nova (NOVA SM3 Assembly.step),
 *   нога   — авторская FreeCAD-сборка Kubina (spotmicroesp32_assembled_...FCStd),
 *   детали robjk — совмещение по общей системе координат его STL.
 * Сцена с этими числами: frames_stl/Hybrid_Nova_robjk.blend.
 * Сверка: паспортные числа Kubina (kinematics/README.md) — L1 10, L2 60.5,
 * L3 111.1, L4 118.5 мм. Расхождение с нашими — в комментариях у каждой строки.
 * ------------------------------------------------------------------------- */
#define SPOTTY_HYBRID_LINKS_MEASURED 0      // ворота: 0, пока M1..M3 не сняты штангенциркулем

static const float HYB_L_FEMUR_MM    = 111.00f;  // ось бедра ↔ ось колена. Kubina L3 = 111.1
static const float HYB_L_TIBIA_MM    = 119.00f;  // ось колена ↔ центр дуги протектора.
                                                 // Kubina L4 = 118.5 (разница 0.5 — в способе
                                                 // определения центра стопы)
static const float HYB_R_FOOT_MM     =  18.83f;  // радиус протектора, подгонка окружности по STL
static const float HYB_L_HIP_MM      =  60.60f;  // ВБОК: ось хипа ↔ плоскость ноги (середина
                                                 // стопы). Kubina L2 = 60.5. Было 10.75!
static const float HYB_L_HIP_DROP_MM =  10.00f;  // ВНИЗ: ось хипа ↔ ось бедра при hip = 0.
                                                 // Kubina L1 = 10. НОВАЯ составляющая:
                                                 // на старой раме она была нулевой.

static const float HYB_BASE_LAT_MM   =  78.16f;  // левый ↔ правый хип (2 × 39.08 по STEP)
#define SPOTTY_HYBRID_BASE_LONG_MEASURED 0
static const float HYB_BASE_LONG_MM  = 282.44f;  // плоскость передних ног ↔ плоскость задних.
                                                 // Было 186 (замер). После сборки — рулеткой,
                                                 // оба борта, как 2026-09-12.

/* ПРЕДЕЛЫ ПО КОРПУСУ (проверка пересечений в сцене, шаг 2 журнала).
 * Знак — как у legIK ниже: hip > 0 ведёт стопу ВНУТРЬ, под корпус.
 * Это пределы геометрии рамы; окна серво (JOINT_MIN/MAX_US) снимаются заново
 * и действуют поверх них. */
static const float HYB_HIP_IN_MAX_FRONT_DEG = 20.0f;  // касание нижней крышки на 23°
static const float HYB_HIP_IN_MAX_REAR_DEG  = 45.0f;  // дальше не проверялось
static const float HYB_HIP_OUT_MAX_DEG      = 45.0f;  // дальше не проверялось

/* ---------------------------------------------------------------------------
 * IK С ДВУМЯ СОСТАВЛЯЮЩИМИ ВЫНОСА.
 *
 * Отличие от legIK() в gait_test.ino ровно одно: ось бедра сидит не на уровне
 * оси хипа, а на HYB_L_HIP_DROP_MM ниже. Поэтому
 *     D = sqrt(y² + z² − L_HIP²)   — глубина стопы от ОСИ ХИПА,
 *     r = D − L_HIP_DROP           — глубина от ОСИ БЕДРА, она и идёт в двухзвенник.
 * Формула угла хипа не меняется. При DROP = 0 функция совпадает со старой.
 *
 * Соглашения те же: x вперёд, y наружу от оси хипа, z вниз от оси хипа;
 * hip = 0 при y = L_HIP; knee + = сгибание; thigh + = вперёд.
 * Проверено обратной подстановкой (FK→IK, 19 801 точка): невязка < 1e-11 мм.
 *
 * ЧТО ПРОВЕРИТЬ В ОСТАЛЬНОМ КОДЕ ПРИ ПЕРЕНОСЕ:
 *   — z и «высота» везде должны значить глубину от ОСИ ХИПА. Угловой движок
 *     (reachOf/kneeForReach/alphaOf) считает от оси бедра: при переводе в высоту
 *     корпуса к нему добавляется DROP.
 *   — hostcheck/harness.cpp:100 вызывает legIK(x, L_HIP, depth, …) с depth от оси
 *     бедра — там нужно depth + DROP.
 *   — bodyShiftAmpMm и опорный прямоугольник (0.5·BASE_LAT + L_HIP) остаются
 *     верными: L_HIP здесь по-прежнему чисто боковой.
 *   — симулятор (sim/spotty_sim/model.py): hip_mm сейчас один; для URDF нужен
 *     второй параметр — вертикальный сдвиг оси бедра.
 * ------------------------------------------------------------------------- */
inline bool legIK_hybrid(float x, float y, float z,
                         float &hip, float &thigh, float &knee) {
  const float F = HYB_L_FEMUR_MM, T = HYB_L_TIBIA_MM;
  const float d2 = y * y + z * z;
  if (d2 < HYB_L_HIP_MM * HYB_L_HIP_MM) return false;
  const float D = sqrtf(d2 - HYB_L_HIP_MM * HYB_L_HIP_MM);
  hip = degrees(atan2f(z, y) - atan2f(D, HYB_L_HIP_MM));

  const float r = D - HYB_L_HIP_DROP_MM;
  if (r <= 0.0f) return false;
  const float L = sqrtf(x * x + r * r);
  if (L > F + T - 0.001f) return false;
  if (L < fabsf(F - T) + 0.001f) return false;

  const float ci = (F * F + T * T - L * L) / (2.0f * F * T);
  knee = degrees(PI - acosf(constrain(ci, -1.0f, 1.0f)));
  const float cg = (L * L + F * F - T * T) / (2.0f * L * F);
  thigh = degrees(atan2f(x, r) - acosf(constrain(cg, -1.0f, 1.0f)));
  return true;
}
