/*
  Robot Vero - Version simple con sensor de distancia y motores

  Objetivo del programa:
  - El robot avanza hacia adelante mientras no tenga un obstaculo cerca.
  - Cuando detecta un obstaculo, se detiene.
  - Luego retrocede un poco para separarse del obstaculo.
  - Despues gira sobre su propio eje buscando un camino libre.
  - Si el camino sigue bloqueado, continua girando.
  - Cuando el sensor detecta suficiente espacio libre adelante, vuelve a avanzar.

  Hardware usado:
  - Un sensor ultrasonico tipo HC-SR04 o compatible.
  - Un driver de motores tipo L298N, TB6612FNG o compatible.
  - Dos motores DC: motor izquierdo y motor derecho.
*/

/* ============================
   PINES DEL DRIVER DE MOTORES
============================ */

// ENA controla la velocidad del motor izquierdo mediante PWM.
const uint8_t ENA = 5;

// IN1 e IN2 controlan el sentido de giro del motor izquierdo.
const uint8_t IN1 = 7;
const uint8_t IN2 = 8;

// ENB controla la velocidad del motor derecho mediante PWM.
const uint8_t ENB = 6;

// IN3 e IN4 controlan el sentido de giro del motor derecho.
const uint8_t IN3 = 9;
const uint8_t IN4 = 10;

/* ============================
   PINES DEL SENSOR ULTRASONICO
============================ */

// US_TRIG es el pin que envia el pulso de medicion al sensor ultrasonico.
const uint8_t US_TRIG = 12;

// US_ECHO es el pin que recibe la respuesta del sensor ultrasonico.
const uint8_t US_ECHO = 2;

/* ============================
   CONFIGURACION GENERAL
============================ */

// Velocidad normal de avance. El valor puede ir de 0 a 255.
// 0 significa motor apagado y 255 significa maxima potencia.
const int PWM_FORWARD = 170;

// Velocidad usada para retroceder despues de detectar un obstaculo.
const int PWM_REVERSE = 100;

// Velocidad usada para girar mientras busca un camino libre.
const int PWM_TURN = 160;

// Distancia minima permitida frente al robot, medida en centimetros.
// Si el sensor mide esta distancia o menos, el robot considera que hay un obstaculo.
const float OBSTACLE_DISTANCE_CM = 25.0;

// Margen extra para confirmar que el camino quedo realmente libre.
// Ejemplo: si OBSTACLE_DISTANCE_CM vale 5 y este margen vale 3,
// el robot vuelve a avanzar solamente cuando mide mas de 8 cm.
const float CLEAR_MARGIN_CM = 3.0;

// Tiempo que el robot retrocede despues de encontrar un obstaculo.
// Esta expresado en milisegundos. 450 ms es un poco menos de medio segundo.
const unsigned long REVERSE_TIME_MS = 450;

// Pausa corta entre lecturas para evitar que el programa lea el sensor demasiado rapido.
const unsigned long SENSOR_PAUSE_MS = 40;

/* ============================
   ESTADOS DEL ROBOT
============================ */

// Un estado indica que esta haciendo el robot en este momento.
// Usar estados hace que el comportamiento sea claro y facil de modificar.
enum RobotState {
  STATE_FORWARD,       // El robot avanza normalmente.
  STATE_REVERSE,       // El robot retrocede un poco para alejarse del obstaculo.
  STATE_TURN_SEARCH    // El robot gira hasta encontrar camino libre.
};

// Estado inicial: al encender, el robot empieza avanzando.
RobotState state = STATE_FORWARD;

// Guarda el momento en que comenzo el estado actual.
// Sirve para saber, por ejemplo, cuanto tiempo lleva retrocediendo.
unsigned long stateStartedAt = 0;

// Indica hacia que lado girara el robot al esquivar el proximo obstaculo.
// Se alterna entre izquierda y derecha para que no siempre gire hacia el mismo lado.
bool turnLeftNext = false;

/* ============================
   FUNCIONES DE MOTORES
============================ */

void motorLeft(int pwm, bool forward) {
  // constrain evita valores fuera del rango valido de PWM.
  // Si por error llega un numero menor que 0, lo convierte en 0.
  // Si llega un numero mayor que 255, lo convierte en 255.
  pwm = constrain(pwm, 0, 255);

  // Para avanzar, IN1 queda encendido e IN2 apagado.
  // Para retroceder, IN1 queda apagado e IN2 encendido.
  digitalWrite(IN1, forward ? HIGH : LOW);
  digitalWrite(IN2, forward ? LOW : HIGH);

  // analogWrite aplica la velocidad al motor.
  analogWrite(ENA, pwm);
}

void motorRight(int pwm, bool forward) {
  // constrain evita valores fuera del rango valido de PWM.
  pwm = constrain(pwm, 0, 255);

  // Para avanzar, IN3 queda encendido e IN4 apagado.
  // Para retroceder, IN3 queda apagado e IN4 encendido.
  digitalWrite(IN3, forward ? HIGH : LOW);
  digitalWrite(IN4, forward ? LOW : HIGH);

  // analogWrite aplica la velocidad al motor.
  analogWrite(ENB, pwm);
}

void stopMotors() {
  // Poner la velocidad en 0 apaga ambos motores.
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);

  // Tambien dejamos los pines de direccion apagados para evitar movimientos no deseados.
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

void moveForward() {
  // Ambos motores avanzan con la misma velocidad.
  // Esto hace que el robot vaya hacia adelante en linea recta.
  motorLeft(PWM_FORWARD, false);
  motorRight(PWM_FORWARD, false);
  Serial.println("Moviendonos para adelante");
}

void moveBackward() {
  // Ambos motores retroceden con la misma velocidad.
  // Esto aleja al robot del obstaculo antes de intentar girar.
  motorLeft(PWM_REVERSE, true);
  motorRight(PWM_REVERSE, true);
  Serial.println("Moviendonos para atras");
}

void rotateInPlace(bool turnLeft) {
  // Para girar sobre su propio eje, un motor avanza y el otro retrocede.
  // Si el motor izquierdo retrocede y el derecho avanza, el robot gira a la izquierda.
  // Si el motor izquierdo avanza y el derecho retrocede, el robot gira a la derecha.
  if (turnLeft) {
    motorLeft(PWM_TURN, false);
    motorRight(PWM_TURN, true);
    Serial.println("Rotando a la izquierda");
  } else {
    motorLeft(PWM_TURN, true);
    motorRight(PWM_TURN, false);
    Serial.println("Rotando a la derecha");
  }
}

/* ============================
   SENSOR DE DISTANCIA
============================ */

float readDistanceCM() {
  // El sensor ultrasonico mide distancia enviando un sonido y esperando el rebote.
  // Primero nos aseguramos de que el pin TRIG este apagado.
  digitalWrite(US_TRIG, LOW);
  delayMicroseconds(2);

  // Enviamos un pulso corto de 10 microsegundos.
  // Ese pulso le dice al sensor que haga una medicion.
  digitalWrite(US_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(US_TRIG, LOW);

  // pulseIn mide cuanto tiempo estuvo encendido el pin ECHO.
  // Ese tiempo representa cuanto demoro el sonido en ir hasta el obstaculo y volver.
  // El limite de 25000 microsegundos evita que el robot quede esperando demasiado si no hay respuesta.
  unsigned long duration = pulseIn(US_ECHO, HIGH, 25000UL);

  // Si duration vale 0, significa que el sensor no recibio eco.
  // En ese caso devolvemos una distancia muy grande para interpretarlo como camino libre.
  if (duration == 0) {
    return 9999.0;
  }

  // Para sensores HC-SR04, dividir el tiempo entre 58 aproxima la distancia en centimetros.
  return duration / 58.0;
}

bool obstacleDetected() {
  // Lee la distancia actual y decide si hay un obstaculo demasiado cerca.
  float distance = readDistanceCM();

  // Mostramos la distancia por Serial para poder depurar desde la computadora.
  Serial.print(F("Distancia: "));
  Serial.print(distance);
  Serial.println(F(" cm"));

  return distance <= OBSTACLE_DISTANCE_CM;
}

bool pathIsClear() {
  // Para decir que el camino esta libre, pedimos un poco mas que la distancia minima.
  // Esto evita que el robot avance y se detenga muchas veces por pequenas variaciones del sensor.
  float distance = readDistanceCM();

  Serial.print(F("Buscando camino libre. Distancia: "));
  Serial.print(distance);
  Serial.println(F(" cm"));

  return distance > (OBSTACLE_DISTANCE_CM + CLEAR_MARGIN_CM);
}

/* ============================
   CAMBIO DE ESTADOS
============================ */

void changeState(RobotState newState) {
  // Guardamos el nuevo estado.
  state = newState;

  // Guardamos el momento exacto en que entro a ese estado.
  // Esto permite controlar acciones que duran cierto tiempo, como retroceder 450 ms.
  stateStartedAt = millis();
}

void startObstacleAvoidance() {
  // Lo primero es detenerse para que el robot no siga empujando contra el obstaculo.
  stopMotors();

  // Alternamos el lado de giro.
  // Si en el obstaculo anterior giro a la derecha, en el siguiente intentara girar a la izquierda.
  turnLeftNext = !turnLeftNext;

  Serial.println(F("Obstaculo detectado: detener, retroceder y buscar camino libre."));

  // Pasamos al estado de retroceso.
  changeState(STATE_REVERSE);
}

/* ============================
   SETUP
============================ */

void setup() {
  // Inicia la comunicacion Serial para ver mensajes de depuracion en la computadora.
  Serial.begin(9600);
  Serial.println(F("Robot Vero simple iniciado."));

  // Configuramos los pines del motor izquierdo como salidas.
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);

  // Configuramos los pines del motor derecho como salidas.
  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  // Configuramos los pines del sensor ultrasonico.
  pinMode(US_TRIG, OUTPUT);
  pinMode(US_ECHO, INPUT);

  // Al iniciar, apagamos los motores para evitar movimientos inesperados.
  stopMotors();
  delay(500);

  // El robot empieza en modo avance.
  changeState(STATE_FORWARD);
}

/* ============================
   LOOP PRINCIPAL
============================ */

void loop() {
  // El loop se ejecuta muchas veces por segundo.
  // En cada vuelta revisamos el estado actual y hacemos la accion correspondiente.

  if (state == STATE_FORWARD) {
    // En este estado el robot avanza normalmente.
    moveForward();

    // Mientras avanza, revisa si aparece un obstaculo adelante.
    if (obstacleDetected()) {
      startObstacleAvoidance();
    }
  }

  else if (state == STATE_REVERSE) {
    // En este estado el robot retrocede durante un tiempo corto.
    moveBackward();

    // millis() devuelve cuantos milisegundos pasaron desde que se encendio Arduino.
    // Restando stateStartedAt sabemos cuanto tiempo lleva retrocediendo.
    if (millis() - stateStartedAt >= REVERSE_TIME_MS) {
      Serial.println(F("Retroceso terminado: comenzando giro de busqueda."));
      changeState(STATE_TURN_SEARCH);
    }
  }

  else if (state == STATE_TURN_SEARCH) {
    // En este estado el robot gira sobre su propio eje.
    // Sigue girando mientras el sensor detecte que el frente esta bloqueado.
    rotateInPlace(turnLeftNext);

    // Si el sensor ve suficiente espacio libre adelante, el robot vuelve a avanzar.
    if (pathIsClear()) {
      Serial.println(F("Camino libre: avanzando nuevamente."));
      changeState(STATE_FORWARD);
    }
  }

  // Pequena pausa para estabilizar las lecturas del sensor y no saturar el puerto Serial.
  delay(SENSOR_PAUSE_MS);
}
