#include "ultrasonic_sensor.h"

#ifdef ARDUINO
#include <Arduino.h>
#endif

UltrasonicSensor::UltrasonicSensor(int trigPin,
                                   int echoPin,
                                   unsigned long timeoutUs,
                                   float maxRangeCm,
                                   unsigned long sampleGapMs)
    : trigPin_(trigPin),
      echoPin_(echoPin),
      timeoutUs_(timeoutUs),
      maxRangeCm_(maxRangeCm),
      sampleGapMs_(sampleGapMs) {}

void UltrasonicSensor::begin() {
#ifdef ARDUINO
  pinMode(trigPin_, OUTPUT);
  pinMode(echoPin_, INPUT);
  digitalWrite(trigPin_, LOW);
#endif
}

void UltrasonicSensor::warmup(int pings) {
#ifdef ARDUINO
  for (int i = 0; i < pings; ++i) {
    (void)readOnceCm();
    delay(60);
  }
#else
  (void)pings;
#endif
}

float UltrasonicSensor::readOnceCm() const {
#ifdef ARDUINO
  digitalWrite(trigPin_, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin_, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin_, LOW);

  const unsigned long duration = pulseIn(echoPin_, HIGH, timeoutUs_);
  return UltrasonicMath::durationToCm(duration, maxRangeCm_);
#else
  return maxRangeCm_;
#endif
}

float UltrasonicSensor::readMedianCm() const {
  const float s1 = readOnceCm();
#ifdef ARDUINO
  delay(sampleGapMs_);
#endif
  const float s2 = readOnceCm();
#ifdef ARDUINO
  delay(sampleGapMs_);
#endif
  const float s3 = readOnceCm();
  return UltrasonicMath::medianOf3(s1, s2, s3);
}
