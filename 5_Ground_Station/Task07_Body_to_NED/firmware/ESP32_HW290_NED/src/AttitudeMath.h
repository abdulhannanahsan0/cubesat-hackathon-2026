#pragma once
#include <math.h>

// Hamilton quaternions, scalar first. q_AB maps coordinates from B to A.
struct Vec3 { double x, y, z; };
struct Quat { double w, x, y, z; };
struct EulerZYX { double roll, pitch, yaw; };  // radians
constexpr double GRAVITY = 9.81;
constexpr double PI_D = 3.14159265358979323846;
inline double clampUnit(double a) { return fmax(-1.0, fmin(1.0, a)); }
inline double norm(Vec3 v) { return sqrt(v.x*v.x + v.y*v.y + v.z*v.z); }
inline Vec3 sub(Vec3 a, Vec3 b) { return {a.x-b.x,a.y-b.y,a.z-b.z}; }
inline Vec3 scale(Vec3 v, double s) { return {s*v.x,s*v.y,s*v.z}; }
inline double dot(Vec3 a, Vec3 b) { return a.x*b.x+a.y*b.y+a.z*b.z; }
inline Quat conjugate(Quat q) { return {q.w,-q.x,-q.y,-q.z}; }
inline double quatNorm(Quat q) { return sqrt(q.w*q.w+q.x*q.x+q.y*q.y+q.z*q.z); }
inline Quat unit(Quat q) {
  double n=quatNorm(q);
  return {q.w/n,q.x/n,q.y/n,q.z/n};  // caller must reject zero/invalid input
}
inline Quat multiply(Quat a, Quat b) {
  return {a.w*b.w-a.x*b.x-a.y*b.y-a.z*b.z,
          a.w*b.x+a.x*b.w+a.y*b.z-a.z*b.y,
          a.w*b.y-a.x*b.z+a.y*b.w+a.z*b.x,
          a.w*b.z+a.x*b.y-a.y*b.x+a.z*b.w};
}
inline Vec3 rotate(Quat q, Vec3 v) {
  Quat p=multiply(multiply(q,{0,v.x,v.y,v.z}),conjugate(q));
  return {p.x,p.y,p.z};
}
inline Quat fromEuler(EulerZYX e) {
  double cr=cos(e.roll/2),sr=sin(e.roll/2);
  double cp=cos(e.pitch/2),sp=sin(e.pitch/2);
  double cy=cos(e.yaw/2),sy=sin(e.yaw/2);
  return {cr*cp*cy+sr*sp*sy,sr*cp*cy-cr*sp*sy,
          cr*sp*cy+sr*cp*sy,cr*cp*sy-sr*sp*cy};
}
inline EulerZYX toEuler(Quat q) {
  // At +/-90 degrees, roll and yaw are not separately identifiable.
  return {atan2(2*(q.w*q.x+q.y*q.z),1-2*(q.x*q.x+q.y*q.y)),
          asin(clampUnit(2*(q.w*q.y-q.z*q.x))),
          atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))};
}
inline Vec3 gravityEuler(EulerZYX e) {
  // R_NB = Rz(yaw) Ry(pitch) Rx(roll); g_B = transpose(R_NB) g_N.
  return {-GRAVITY*sin(e.pitch),
          GRAVITY*sin(e.roll)*cos(e.pitch),
          GRAVITY*cos(e.roll)*cos(e.pitch)};
}
inline double eulerRateGain(EulerZYX e) {
  // Singularity indicator, NOT the exact matrix condition number.
  double c=fabs(cos(e.pitch));
  return c<1e-8 ? INFINITY : 1.0/c;
}
inline Vec3 eulerRates(EulerZYX e, Vec3 bodyRates) {
  double c=cos(e.pitch);
  if (fabs(c)<1e-8) return {NAN,NAN,NAN};
  double a=sin(e.roll)*bodyRates.y+cos(e.roll)*bodyRates.z;
  return {bodyRates.x+tan(e.pitch)*a,
          cos(e.roll)*bodyRates.y-sin(e.roll)*bodyRates.z,a/c};
}
