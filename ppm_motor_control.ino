// ============================================================
// PPM协议四轮遥控车 - 差速转向
// ============================================================
// 接收机：PPM输出 → Pin 2 (INT0)
// 
// ========== 电机引脚实际接线 ==========
// 前右轮：PWM=Pin11, INA=Pin32, INB=Pin30  (代码中的pwm1/ina1/inb1)
// 前左轮：PWM=Pin12, INA=Pin33, INB=Pin31  (代码中的pwm2/ina2/inb2)
// 后左轮：PWM=Pin5,  INA=Pin45, INB=Pin43  (代码中的pwm1_back/ina1_back/inb1_back)
// 后右轮：PWM=Pin46, INA=Pin44, INB=Pin47  (代码中的pwm2_back/ina2_back/inb2_back)
// 
// ========== 电机方向控制 ==========
// 前进：INA=LOW,  INB=HIGH (后右轮相反：INA=HIGH, INB=LOW)
// 后退：INA=HIGH, INB=LOW  (后右轮相反：INA=LOW,  INB=HIGH)
// 
// ========== 遥控通道分配 ==========
// CH1 (ppmChannels[0]) = 转向
// CH3 (ppmChannels[2]) = 油门
// CH5 (ppmChannels[4]) = 安全开关
// ============================================================

// ========== PPM协议配置 ==========
#define PPM_CHANNELS 8
#define PPM_PIN 2

#define PPM_MIN_PULSE 300
#define PPM_MAX_PULSE 2500
#define PPM_FRAME_GAP 3000

// PPM数据
volatile uint16_t ppmChannels[PPM_CHANNELS];
volatile uint16_t ppmBuffer[PPM_CHANNELS];
volatile uint8_t ppmCounter = 0;
volatile uint32_t ppmLastTime = 0;
volatile bool ppmNewFrame = false;

unsigned long lastPpmUpdate = 0;

// PPM中断服务函数
void ppmISR() {
  uint32_t currentTime = micros();
  uint32_t pulseWidth = currentTime - ppmLastTime;
  ppmLastTime = currentTime;
  
  if (pulseWidth > PPM_FRAME_GAP) {
    ppmCounter = 0;
    ppmNewFrame = true;
    for (int i = 0; i < PPM_CHANNELS; i++) {
      ppmChannels[i] = ppmBuffer[i];
    }
  }
  else if (pulseWidth >= PPM_MIN_PULSE && pulseWidth <= PPM_MAX_PULSE) {
    if (ppmCounter < PPM_CHANNELS) {
      ppmBuffer[ppmCounter] = pulseWidth;
      ppmCounter++;
    }
  }
}

// ========== 电机引脚配置 ==========
// 电机1 - 前左轮
const int pwm1 = 11;
const int ina1 = 32;
const int inb1 = 30;

// 电机2 - 前右轮
const int pwm2 = 12;
const int ina2 = 33;
const int inb2 = 31;

// 电机3 - 后左轮
const int pwm1_back = 5;
const int ina1_back = 45;
const int inb1_back = 43;

// 电机4 - 后右轮
const int pwm2_back = 46;
const int ina2_back = 44;
const int inb2_back = 47;

// ========== 控制参数 ==========
const int THROTTLE_DEADBAND = 50;  // 增加死区避免边界跳变
const int STEERING_DEADBAND = 50;
int max_speed = 150;

// PWM滤波变量
uint16_t filtered_throttle = 1500;
uint16_t filtered_steering = 1500;
const float FILTER_ALPHA = 0.7; // 滤波系数，越小越平滑

void setup() {
  Serial.begin(9600);
  
  Serial.println("========================================");
  Serial.println("PPM四轮差速转向遥控车");
  Serial.println("========================================");
  Serial.println("接线：PPM → Pin 2 (INT0)");
  Serial.println("通道分配：");
  Serial.println("  CH1 = 转向");
  Serial.println("  CH3 = 油门");
  Serial.println("========================================");
  
  // 初始化通道值
  for (int i = 0; i < PPM_CHANNELS; i++) {
    ppmChannels[i] = 1500;
    ppmBuffer[i] = 1500;
  }
  
  // 设置PPM中断
  pinMode(PPM_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(PPM_PIN), ppmISR, RISING);
  Serial.println("✓ PPM中断已设置");
  
  // 初始化电机引脚
  pinMode(pwm1, OUTPUT);
  pinMode(ina1, OUTPUT);
  pinMode(inb1, OUTPUT);
  pinMode(pwm2, OUTPUT);
  pinMode(ina2, OUTPUT);
  pinMode(inb2, OUTPUT);
  pinMode(pwm1_back, OUTPUT);
  pinMode(ina1_back, OUTPUT);
  pinMode(inb1_back, OUTPUT);
  pinMode(pwm2_back, OUTPUT);
  pinMode(ina2_back, OUTPUT);
  pinMode(inb2_back, OUTPUT);
  
  // 初始化电机
  digitalWrite(ina1, LOW);
  digitalWrite(inb1, LOW);
  digitalWrite(ina2, LOW);
  digitalWrite(inb2, LOW);
  digitalWrite(ina1_back, LOW);
  digitalWrite(inb1_back, LOW);
  digitalWrite(ina2_back, LOW);
  digitalWrite(inb2_back, LOW);
  analogWrite(pwm1, 0);
  analogWrite(pwm2, 0);
  analogWrite(pwm1_back, 0);
  analogWrite(pwm2_back, 0);
  delay(100);
  
  stop_all_motors();
  Serial.println("✓ 电机已初始化");
  
  Serial.println("========================================");
  Serial.println("✓ 系统就绪");
  Serial.println("========================================");
  Serial.println();
  
  delay(1000);
}

bool isPpmValid() {
  return (millis() - lastPpmUpdate < 1000);
}

// PWM滤波函数（低通滤波）
uint16_t filterPWM(uint16_t new_value, uint16_t old_value) {
  return (uint16_t)(FILTER_ALPHA * new_value + (1.0 - FILTER_ALPHA) * old_value);
}

// ========== 电机控制 ==========
void stop_all_motors() {
  digitalWrite(ina1, HIGH);
  digitalWrite(inb1, HIGH);
  digitalWrite(ina2, HIGH);
  digitalWrite(inb2, HIGH);
  digitalWrite(ina1_back, HIGH);
  digitalWrite(inb1_back, HIGH);
  digitalWrite(ina2_back, HIGH);
  digitalWrite(inb2_back, HIGH);
  analogWrite(pwm1, 0);
  analogWrite(pwm2, 0);
  analogWrite(pwm1_back, 0);
  analogWrite(pwm2_back, 0);
}

void set_motor_direction(bool fl_fwd, bool fr_fwd, bool rl_fwd, bool rr_fwd) {
  // 前左
  digitalWrite(ina1, fl_fwd ? LOW : HIGH);
  digitalWrite(inb1, fl_fwd ? HIGH : LOW);
  
  // 前右
  digitalWrite(ina2, fr_fwd ? LOW : HIGH);
  digitalWrite(inb2, fr_fwd ? HIGH : LOW);
  
  // 后左
  digitalWrite(ina1_back, rl_fwd ? LOW : HIGH);
  digitalWrite(inb1_back, rl_fwd ? HIGH : LOW);
  
  // 后右
  digitalWrite(ina2_back, rr_fwd ? HIGH : LOW);
  digitalWrite(inb2_back, rr_fwd ? LOW : HIGH);
}

void set_motor_speed(int left, int right) {
  left = constrain(left, 0, max_speed);
  right = constrain(right, 0, max_speed);
  
  analogWrite(pwm1, left);
  analogWrite(pwm2, right);
  analogWrite(pwm1_back, left);
  analogWrite(pwm2_back, right);
}

// 单独控制每个电机的方向和速度
void set_individual_motors(int m1_speed, bool m1_fwd, int m2_speed, bool m2_fwd, 
                           int m3_speed, bool m3_fwd, int m4_speed, bool m4_fwd) {
  // 电机1 - 前左
  digitalWrite(ina1, m1_fwd ? LOW : HIGH);
  digitalWrite(inb1, m1_fwd ? HIGH : LOW);
  analogWrite(pwm1, constrain(m1_speed, 0, max_speed));
  
  // 电机2 - 前右
  digitalWrite(ina2, m2_fwd ? LOW : HIGH);
  digitalWrite(inb2, m2_fwd ? HIGH : LOW);
  analogWrite(pwm2, constrain(m2_speed, 0, max_speed));
  
  // 电机3 - 后左
  digitalWrite(ina1_back, m3_fwd ? LOW : HIGH);
  digitalWrite(inb1_back, m3_fwd ? HIGH : LOW);
  analogWrite(pwm1_back, constrain(m3_speed, 0, max_speed));
  
  // 电机4 - 后右 (反向)
  digitalWrite(ina2_back, m4_fwd ? HIGH : LOW);
  digitalWrite(inb2_back, m4_fwd ? LOW : HIGH);
  analogWrite(pwm2_back, constrain(m4_speed, 0, max_speed));
}

// ========== 控制：前进、后退、差速转向、原地转向 ==========
void differential_control(uint16_t throttle, uint16_t steering) {
  
  // 油门居中 - 原地转向
  if (throttle >= 1500 - THROTTLE_DEADBAND && throttle <= 1500 + THROTTLE_DEADBAND) {
    
    // 原地左转
    if (steering < 1500 - STEERING_DEADBAND) {
      int turn_speed = map(steering, 1500 - STEERING_DEADBAND, 1000, 0, max_speed * 0.8);
      
      // 左侧后退，右侧前进
      // 电机1 前左后退
      digitalWrite(ina1, HIGH);
      digitalWrite(inb1, LOW);
      analogWrite(pwm1, turn_speed);
      
      // 电机2 前右前进
      digitalWrite(ina2, LOW);
      digitalWrite(inb2, HIGH);
      analogWrite(pwm2, turn_speed);
      
      // 电机3 后左后退
      digitalWrite(ina1_back, HIGH);
      digitalWrite(inb1_back, LOW);
      analogWrite(pwm1_back, turn_speed);
      
      // 电机4 后右前进
      digitalWrite(ina2_back, HIGH);
      digitalWrite(inb2_back, LOW);
      analogWrite(pwm2_back, turn_speed);
    }
    // 原地右转
    else if (steering > 1500 + STEERING_DEADBAND) {
      int turn_speed = map(steering, 1500 + STEERING_DEADBAND, 2000, 0, max_speed * 0.8);
      
      // 左侧前进，右侧后退
      // 电机1 前左前进
      digitalWrite(ina1, LOW);
      digitalWrite(inb1, HIGH);
      analogWrite(pwm1, turn_speed);
      
      // 电机2 前右后退
      digitalWrite(ina2, HIGH);
      digitalWrite(inb2, LOW);
      analogWrite(pwm2, turn_speed);
      
      // 电机3 后左前进
      digitalWrite(ina1_back, LOW);
      digitalWrite(inb1_back, HIGH);
      analogWrite(pwm1_back, turn_speed);
      
      // 电机4 后右后退
      digitalWrite(ina2_back, LOW);
      digitalWrite(inb2_back, HIGH);
      analogWrite(pwm2_back, turn_speed);
    }
    // 停止
    else {
      stop_all_motors();
    }
  }
  // 前进 + 差速转向
  else if (throttle > 1500 + THROTTLE_DEADBAND) {
    int base_speed = map(throttle, 1500 + THROTTLE_DEADBAND, 2000, 0, max_speed);
    int left_speed = base_speed;
    int right_speed = base_speed;
    
    // 前进左转：左侧慢，右侧快
    if (steering < 1500 - STEERING_DEADBAND) {
      float factor = map(steering, 1500 - STEERING_DEADBAND, 1000, 0, 100) / 100.0;
      left_speed = base_speed * (1.0 - factor * 0.7);  // 左侧减速
    }
    // 前进右转：左侧快，右侧慢
    else if (steering > 1500 + STEERING_DEADBAND) {
      float factor = map(steering, 1500 + STEERING_DEADBAND, 2000, 0, 100) / 100.0;
      right_speed = base_speed * (1.0 - factor * 0.7);  // 右侧减速
    }
    
    // 所有电机前进，左右速度不同
    // 实际接线：Pin11=前右, Pin12=前左, Pin5=后左, Pin46=后右
    
    // Pin 11 - 前右前进
    digitalWrite(ina1, LOW);
    digitalWrite(inb1, HIGH);
    analogWrite(pwm1, right_speed);  // 右侧速度
    
    // Pin 12 - 前左前进
    digitalWrite(ina2, LOW);
    digitalWrite(inb2, HIGH);
    analogWrite(pwm2, left_speed);  // 左侧速度
    
    // Pin 5 - 后左前进
    digitalWrite(ina1_back, LOW);
    digitalWrite(inb1_back, HIGH);
    analogWrite(pwm1_back, left_speed);  // 左侧速度
    
    // Pin 46 - 后右前进
    digitalWrite(ina2_back, HIGH);
    digitalWrite(inb2_back, LOW);
    analogWrite(pwm2_back, right_speed);  // 右侧速度
    
    // 调试输出
    static unsigned long lastDebug = 0;
    if (millis() - lastDebug > 500) {
      lastDebug = millis();
      Serial.print("前进 L:");
      Serial.print(left_speed);
      Serial.print(" R:");
      Serial.print(right_speed);
      Serial.print(" | 前左:");
      Serial.print(left_speed);
      Serial.print(" 前右:");
      Serial.print(right_speed);
      Serial.print(" 后左:");
      Serial.print(left_speed);
      Serial.print(" 后右:");
      Serial.println(right_speed);
    }
  }
  // 后退 + 差速转向
  else if (throttle < 1500 - THROTTLE_DEADBAND) {
    int base_speed = map(throttle, 1500 - THROTTLE_DEADBAND, 1000, 0, max_speed);
    int left_speed = base_speed;
    int right_speed = base_speed;
    
    // 后退左转：左侧慢，右侧快
    if (steering < 1500 - STEERING_DEADBAND) {
      float factor = map(steering, 1500 - STEERING_DEADBAND, 1000, 0, 100) / 100.0;
      left_speed = base_speed * (1.0 - factor * 0.7);  // 左侧减速
    }
    // 后退右转：左侧快，右侧慢
    else if (steering > 1500 + STEERING_DEADBAND) {
      float factor = map(steering, 1500 + STEERING_DEADBAND, 2000, 0, 100) / 100.0;
      right_speed = base_speed * (1.0 - factor * 0.7);  // 右侧减速
    }
    
    // 所有电机后退，左右速度不同
    // 实际接线：Pin11=前右, Pin12=前左, Pin5=后左, Pin46=后右
    
    // Pin 11 - 前右后退
    digitalWrite(ina1, HIGH);
    digitalWrite(inb1, LOW);
    analogWrite(pwm1, right_speed);  // 右侧速度
    
    // Pin 12 - 前左后退
    digitalWrite(ina2, HIGH);
    digitalWrite(inb2, LOW);
    analogWrite(pwm2, left_speed);  // 左侧速度
    
    // Pin 5 - 后左后退
    digitalWrite(ina1_back, HIGH);
    digitalWrite(inb1_back, LOW);
    analogWrite(pwm1_back, left_speed);  // 左侧速度
    
    // Pin 46 - 后右后退
    digitalWrite(ina2_back, LOW);
    digitalWrite(inb2_back, HIGH);
    analogWrite(pwm2_back, right_speed);  // 右侧速度
  }
}

// ========== 主循环 ==========
void loop() {
  static unsigned long lastPrint = 0;
  static unsigned long lastControl = 0;
  
  // 检测新帧
  if (ppmNewFrame) {
    ppmNewFrame = false;
    lastPpmUpdate = millis();
  }
  
  // 50Hz控制频率 - 优先执行，不受串口影响
  if (millis() - lastControl >= 20) {
    lastControl = millis();
    
    // 控制电机（实时性优先）
    if (isPpmValid()) {
      // 应用PWM滤波，平滑信号
      filtered_throttle = filterPWM(ppmChannels[2], filtered_throttle);
      filtered_steering = filterPWM(ppmChannels[0], filtered_steering);
      
      uint16_t throttle = filtered_throttle; // CH3=油门（滤波后）
      uint16_t steering = filtered_steering; // CH1=转向（滤波后）
      uint16_t safety_switch = ppmChannels[4]; // CH5=安全开关
      
      // 检查安全开关
      if (safety_switch > 1500) {
        // 安全开关打开，允许移动
        differential_control(throttle, steering);
      } else {
        // 安全开关关闭，停止所有电机
        stop_all_motors();
      }
    } else {
      stop_all_motors();
    }
  }
  
  // 简化调试输出（500ms一次，不影响控制）
  if (millis() - lastPrint >= 500) {
    lastPrint = millis();
    
    if (isPpmValid()) {
      Serial.print("CH1:");
      Serial.print(ppmChannels[0]);
      Serial.print(" CH3:");
      Serial.print(ppmChannels[2]);
      Serial.print(" CH5:");
      Serial.print(ppmChannels[4]);
      Serial.print(" | 滤波:");
      Serial.print(filtered_steering);
      Serial.print(",");
      Serial.println(filtered_throttle);
    } else {
      Serial.println("!!! 信号丢失 !!!");
    }
  }
}

