#ifndef HUIYA_CORE_INC_ROUTE_STRAIGHT_H_
#define HUIYA_CORE_INC_ROUTE_STRAIGHT_H_
#include "route_path.h"

// When measured line points count as one straight line: shared by the Start
// heading and the marker zones below.
static const size_t kRouteStraightMinPoints = 4;
static const float kRouteStraightMinSpanM = .03f;
static const float kRouteStraightMaxResidualM = .004f;
// A row's line point lies at most .31 m past its axle (route_path.c's limits).
static const float kRouteStraightReachM = .35f;
// A marker's recorded position is off by up to about 20 mm, so only 80 of the
// 100 mm the rules make straight are used on each side.
static const float kRouteStraightReadErrorM = .02f;
// Rows closer together than this have no direction (route_width.c refuses).
// route_path.c places the last row at least kRoutePathEndStepM past the row
// before it, so the Goal row always passes this.
static const float kRouteStraightMinStepM = .00011f;
// Rows farther apart than this are a gap (route_width.c refuses).
static const float kRouteStraightMaxStepM = .2f;

// The one check of a path row that route_width.c makes on the rows it is
// given and this builder makes on every row it writes: a finite point within
// 100 m, and, after a previous row, between the two limits above from it.
bool RouteStraightRowValid(const RoutePathPoint* previous, RoutePathPoint p);
float RouteStraightStepLength(RoutePathPoint from, RoutePathPoint to);

typedef enum {
  kRouteStraightIdle,
  kRouteStraightRunning,
  kRouteStraightDone
} RouteStraightStatus;
typedef struct {
  float distance_m;
  RoutePathPoint shift;  // From the measured row onto the straight line.
  // How the shift changes per metre of distance outside the zone, so the path
  // leaves the line in the line's direction.
  RoutePathPoint slope;
} RouteStraightEdge;
typedef struct {
  float net_m, variation_m;  // 横ずれの符号付きの変化と、各変化の絶対値の合計。
} RouteStraightTrend;
typedef struct {
  RoutePath* path;
  float half_m, fade_m;
  float low_m, high_m;  // The current zone; overlapping zones are one.
  float after_m;
  RoutePathPoint measured;  // The last written row as it was measured.
  float measured_length_m;  // Of the rows as measured, up to the last written.
  RoutePathPoint origin, sum, axis, first_seen, last_seen;
  float xx, xy, yy, residual_m;
  RouteStraightEdge before, enter, leave;
  float enter_along_m, leave_along_m;
  RoutePathPoint leave_point;  // Where the last row in the zone goes.
  float leave_across_m;
  float fit_n, fit_s, fit_a, fit_ss, fit_sa;  // Sideways offset over distance.
  size_t event, row, scan, index, seen;
  size_t zones, straight_zones;
  size_t last_work, total_work;
  unsigned phase;
  RouteStraightStatus status;
  bool open, straight, has_rows;
  bool project_enter, project_leave;
  RouteStraightTrend enter_trend, leave_trend;
} RouteStraightBuilder;
// The course is straight for 100 mm (lock_m) on both sides of Start, Goal and
// every crossing (rules 2-4, 2-7). The zone of 80 mm on both sides gets one
// line over ALL line points the record measured in it, and the path's rows in
// the zone move square onto it: no row moves along the line, so the marker
// keeps its place. Zones whose 100 mm touch are one.
// 交差だけの区間で、端の外側 fade_m（120 mm）の全行が同じ直線から
// 4 mm 以内で、横ずれの変化の総量が正味の変化の絶対値の 2 倍以上の
// 側だけ、全長で投影の重みを 1 から 0 に戻す。緩い曲がりを残すため、
// 一方向の変化が大きい側は隣の行で一時的に向きが変わっても従来どおり。
// Start・Goal・通過ゲートを含む区間と、隣と接続が重なる側、直線の
// 続きと確認できない側では、以下の端の移動と傾きだけを使う。
// Otherwise rows outside keep their measured shape; the edge shift
// fades out over fade_m, or over the gap to the next zone. The fade also takes
// the measured rows' sideways slope just outside the edge (fitted over 30 mm
// to the rows within 4 mm of the line), so the path leaves the line in its
// direction, without a bend; the slope is
// cut so that no row moves by more than 4 mm times the fade.
// A zone stays as measured when its points OR its rows (a row may be filled in
// from a point far outside) do not make a straight line by the limits above,
// or its rows would not stay in order or .11 mm apart where they are written.
// So no row moves by more than 4 mm.
// Every row, up to the last one, is written through one check
// (RouteStraightRowValid against the row written before it). A row whose
// moved place would fail it is not moved: it stays as measured. Rows outside
// the zones and their fades are not touched.
// Corner events have no zone. Every work unit handles one row or one event. The
// caller owns path->points; events must be finite and sorted.
bool RouteStraightBegin(RouteStraightBuilder* builder, RoutePath* path,
                        float lock_m, float fade_m);
RouteStraightStatus RouteStraightStep(RouteStraightBuilder* builder,
                                      size_t budget);
#endif  // HUIYA_CORE_INC_ROUTE_STRAIGHT_H_
