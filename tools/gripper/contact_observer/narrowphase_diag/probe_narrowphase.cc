// Read-only Bullet 3.24 narrowphase diagnostic for A03.
// Loads exact SDF tip boxes (left_3, right_3) and gauge cylinder (probe),
// matches gz-physics7 bullet-featherstone margins (setSafeMargin with 0.1),
// and runs btGjkPairDetector directly against installed libBulletCollision 3.24
// under controlled single-variable ablations. No physics plugins or models edited.
#include <BulletCollision/CollisionShapes/btBoxShape.h>
#include <BulletCollision/CollisionShapes/btCylinderShape.h>
#include <BulletCollision/NarrowPhaseCollision/btGjkEpaPenetrationDepthSolver.h>
#include <BulletCollision/NarrowPhaseCollision/btGjkPairDetector.h>
#include <BulletCollision/NarrowPhaseCollision/btPersistentManifold.h>
#include <BulletCollision/NarrowPhaseCollision/btVoronoiSimplexSolver.h>

#include <sdf/Box.hh>
#include <sdf/Collision.hh>
#include <sdf/Cylinder.hh>
#include <sdf/Geometry.hh>
#include <sdf/Link.hh>
#include <sdf/Model.hh>
#include <sdf/Root.hh>
#include <sdf/World.hh>

#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

namespace {

btTransform toBt(const gz::math::Pose3d &p, double scale = 1.0) {
  btQuaternion q(static_cast<btScalar>(p.Rot().X()),
                 static_cast<btScalar>(p.Rot().Y()),
                 static_cast<btScalar>(p.Rot().Z()),
                 static_cast<btScalar>(p.Rot().W()));
  btVector3 t(static_cast<btScalar>(p.Pos().X() * scale),
              static_cast<btScalar>(p.Pos().Y() * scale),
              static_cast<btScalar>(p.Pos().Z() * scale));
  return btTransform(q, t);
}

struct CaptureResult : public btDiscreteCollisionDetectorInterface::Result {
  bool hasPoint = false;
  btVector3 normalOnB{0, 0, 0};
  btVector3 pointOnB{0, 0, 0};
  btScalar distance = std::numeric_limits<btScalar>::quiet_NaN();

  void setShapeIdentifiersA(int, int) override {}
  void setShapeIdentifiersB(int, int) override {}
  void addContactPoint(const btVector3 &normalOnBInWorld,
                       const btVector3 &pointInWorld,
                       btScalar depth) override {
    hasPoint = true;
    normalOnB = normalOnBInWorld;
    pointOnB = pointInWorld;
    distance = depth;
  }
};

struct TipSpec {
  std::string name;
  gz::math::Vector3d size;
  gz::math::Pose3d worldPose;
};

void runProbe(const std::string &probeName,
              const TipSpec &tip,
              double cylRadius,
              double cylLength,
              const gz::math::Pose3d &cylWorldPose,
              btScalar equalVertexThreshold,
              const btVector3 &initAxis,
              bool zeroMargin,
              double scale) {
  btVector3 boxHalf(static_cast<btScalar>(tip.size.X() * 0.5 * scale),
                    static_cast<btScalar>(tip.size.Y() * 0.5 * scale),
                    static_cast<btScalar>(tip.size.Z() * 0.5 * scale));
  btVector3 cylHalf(static_cast<btScalar>(cylRadius * scale),
                    static_cast<btScalar>(cylRadius * scale),
                    static_cast<btScalar>(cylLength * 0.5 * scale));

  btBoxShape box(boxHalf);
  btCylinderShapeZ cyl(cylHalf);
  if (zeroMargin) {
    box.setMargin(0.0f);
    cyl.setMargin(0.0f);
    // Re-sync implicit dimensions with margin=0 so outer dimensions stay exact
    box.setSafeMargin(boxHalf, 0.0f);
    cyl.setSafeMargin(cylHalf, 0.0f);
  } else {
    box.setSafeMargin(boxHalf, 0.1f);
    cyl.setSafeMargin(cylHalf, 0.1f);
  }

  // Exact contactBreakingThreshold matching btPersistentManifold
  const btScalar cbtBox = box.getContactBreakingThreshold(gContactBreakingThreshold);
  const btScalar cbtCyl = cyl.getContactBreakingThreshold(gContactBreakingThreshold);
  const btScalar cbt = btMin(cbtBox, cbtCyl);

  btVoronoiSimplexSolver simplex;
  simplex.setEqualVertexThreshold(equalVertexThreshold);
  btGjkEpaPenetrationDepthSolver epa;

  btGjkPairDetector gjk(&box, &cyl, &simplex, &epa);
  gjk.setCachedSeparatingAxis(initAxis);

  btDiscreteCollisionDetectorInterface::ClosestPointInput input;
  input.m_transformA = toBt(tip.worldPose, scale);
  input.m_transformB = toBt(cylWorldPose, scale);
  input.m_maximumDistanceSquared = BT_LARGE_FLOAT;

  CaptureResult out;
  gjk.getClosestPointsNonVirtual(input, out, nullptr);

  // Bullet's btManifoldResult::addContactPoint keeps a point iff distance <= contactBreakingThreshold
  const bool keptByManifold = out.hasPoint && (out.distance <= cbt);
  const btScalar depthMm = out.hasPoint ? (-out.distance / static_cast<btScalar>(scale) * 1000.0f)
                                        : std::numeric_limits<btScalar>::quiet_NaN();

  // Compute expected local normal of tip in world frame:
  // left_3 is on +Y of fixture, so cylinder->box normal is +Y_fixture; right_3 is -Y_fixture.
  const btMatrix3x3 rotA = input.m_transformA.getBasis();
  const btVector3 expectedNormalWorld =
      (tip.name == "left_3") ? rotA.getColumn(1) : -rotA.getColumn(1);
  double normalDeg = std::numeric_limits<double>::quiet_NaN();
  if (out.hasPoint && out.normalOnB.length() > 1e-6f) {
    double dot = static_cast<double>(out.normalOnB.normalized().dot(expectedNormalWorld.normalized()));
    if (dot > 1.0) dot = 1.0;
    if (dot < -1.0) dot = -1.0;
    normalDeg = std::acos(dot) * 180.0 / M_PI;
  }

  std::cout << probeName << '\t' << tip.name
            << '\t' << (out.hasPoint ? 1 : 0)
            << '\t' << (keptByManifold ? 1 : 0)
            << '\t' << depthMm
            << '\t' << (cbt / scale * 1000.0)
            << '\t' << normalDeg
            << '\t' << out.normalOnB.x() << '\t' << out.normalOnB.y() << '\t' << out.normalOnB.z()
            << '\t' << gjk.m_lastUsedMethod
            << '\t' << gjk.m_curIter
            << '\t' << gjk.m_degenerateSimplex
            << '\t' << simplex.numVertices()
            << '\t' << (box.getMargin() / scale * 1000.0)
            << '\t' << (cyl.getMargin() / scale * 1000.0)
            << '\n';
}

}  // namespace

int main(int argc, char **argv) {
  static_assert(sizeof(btScalar) == 4, "Expected single-precision Bullet build");
  if (argc != 2) {
    std::cerr << "Usage: probe_narrowphase <scene.sdf>\n";
    return 2;
  }
  sdf::Root root;
  const auto errs = root.Load(argv[1]);
  if (!errs.empty() || root.WorldCount() != 1) return 3;
  const auto *world = root.WorldByIndex(0);
  const auto *fixture = world->ModelByName("fixture");
  const auto *gauge = world->ModelByName("gauge");
  if (!fixture || !gauge) return 4;
  const auto *fixedLink = fixture->LinkByName("fixed");
  const auto *pinLink = gauge->LinkByName("pin");
  if (!fixedLink || !pinLink) return 5;

  const auto fixturePose = fixture->RawPose() * fixedLink->RawPose();
  const auto gaugePose = gauge->RawPose() * pinLink->RawPose();

  std::vector<TipSpec> tips;
  for (uint64_t i = 0; i < fixedLink->CollisionCount(); ++i) {
    const auto *col = fixedLink->CollisionByIndex(i);
    if (col->Name() == "left_3" || col->Name() == "right_3") {
      const auto *box = col->Geom()->BoxShape();
      if (!box) return 6;
      tips.push_back(TipSpec{col->Name(), box->Size(), fixturePose * col->RawPose()});
    }
  }
  if (tips.size() != 2) return 7;

  const auto *probeCol = pinLink->CollisionByName("probe");
  if (!probeCol || !probeCol->Geom()->CylinderShape()) return 8;
  const double cylRadius = probeCol->Geom()->CylinderShape()->Radius();
  const double cylLength = probeCol->Geom()->CylinderShape()->Length();
  const auto cylWorldPose = gaugePose * probeCol->RawPose();

  std::cout << std::setprecision(9);
  for (const auto &tip : tips) {
    runProbe("bullet_default", tip, cylRadius, cylLength, cylWorldPose,
             VORONOI_DEFAULT_EQUAL_VERTEX_THRESHOLD, btVector3(0, 1, 0), false, 1.0);
    runProbe("thresh_1e-12", tip, cylRadius, cylLength, cylWorldPose,
             1e-12f, btVector3(0, 1, 0), false, 1.0);
    runProbe("thresh_0", tip, cylRadius, cylLength, cylWorldPose,
             0.0f, btVector3(0, 1, 0), false, 1.0);
    runProbe("axis_negY", tip, cylRadius, cylLength, cylWorldPose,
             VORONOI_DEFAULT_EQUAL_VERTEX_THRESHOLD, btVector3(0, -1, 0), false, 1.0);
    runProbe("margin_0", tip, cylRadius, cylLength, cylWorldPose,
             VORONOI_DEFAULT_EQUAL_VERTEX_THRESHOLD, btVector3(0, 1, 0), true, 1.0);
    runProbe("scale_10x", tip, cylRadius, cylLength, cylWorldPose,
             VORONOI_DEFAULT_EQUAL_VERTEX_THRESHOLD, btVector3(0, 1, 0), false, 10.0);
  }
  return 0;
}
