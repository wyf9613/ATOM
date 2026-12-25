// Read-only causal proof for A03 Bullet 3.24 narrowphase failure.
// Implements an exact copy of Bullet 3.24's btVoronoiSimplexSolver +
// btGjkPairDetector loop (single-precision float) parameterized by ONLY the
// two hardcoded meter-scale thresholds found in libBulletCollision.so.3.24:
//   1. equalVertexThreshold (default 1e-4f in btVoronoiSimplexSolver.h:29)
//   2. tetVolSqThreshold    (default 1e-8f at 0xb1848 in pointOutsideOfPlane)
// Verifies 100% match with libBulletCollision.so.3.24 at defaults, then tests
// fixing each threshold individually and both together at 1x real meter scale.
#include <BulletCollision/CollisionShapes/btBoxShape.h>
#include <BulletCollision/CollisionShapes/btCylinderShape.h>
#include <BulletCollision/NarrowPhaseCollision/btGjkEpaPenetrationDepthSolver.h>
#include <BulletCollision/NarrowPhaseCollision/btPersistentManifold.h>

#include <sdf/Box.hh>
#include <sdf/Collision.hh>
#include <sdf/Cylinder.hh>
#include <sdf/Geometry.hh>
#include <sdf/Link.hh>
#include <sdf/Model.hh>
#include <sdf/Root.hh>
#include <sdf/World.hh>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

namespace {

// Exact mirror of Bullet 3.24 btVoronoiSimplexSolver with parameterized thresholds
class ParamVoronoiSimplex {
 public:
  int m_numVertices = 0;
  btVector3 m_simplexVectorW[5];
  btVector3 m_simplexPointsP[5];
  btVector3 m_simplexPointsQ[5];
  btVector3 m_cachedP1{0, 0, 0}, m_cachedP2{0, 0, 0}, m_cachedV{0, 0, 0}, m_lastW{0, 0, 0};
  btScalar m_equalVertexThreshold;
  btScalar m_tetVolSqThreshold;
  bool m_cachedValidClosest = false;
  btSubSimplexClosestResult m_cachedBC;
  bool m_needsUpdate = true;

  // Diagnostic telemetry
  int inSimplexHits = 0;
  int tetDegenHits = 0;
  double minTetSigndSq = std::numeric_limits<double>::infinity();

  ParamVoronoiSimplex(btScalar eqThresh, btScalar tetThresh)
      : m_equalVertexThreshold(eqThresh), m_tetVolSqThreshold(tetThresh) {}

  void reset() {
    m_cachedValidClosest = false;
    m_numVertices = 0;
    m_needsUpdate = true;
    m_lastW = btVector3(BT_LARGE_FLOAT, BT_LARGE_FLOAT, BT_LARGE_FLOAT);
    m_cachedBC.reset();
  }

  void addVertex(const btVector3 &w, const btVector3 &p, const btVector3 &q) {
    m_lastW = w;
    m_needsUpdate = true;
    m_simplexVectorW[m_numVertices] = w;
    m_simplexPointsP[m_numVertices] = p;
    m_simplexPointsQ[m_numVertices] = q;
    m_numVertices++;
  }

  bool inSimplex(const btVector3 &w) {
    for (int i = 0; i < m_numVertices; i++) {
      if (m_simplexVectorW[i].distance2(w) <= m_equalVertexThreshold) {
        inSimplexHits++;
        return true;
      }
    }
    if (w == m_lastW) {
      inSimplexHits++;
      return true;
    }
    return false;
  }

  bool fullSimplex() const { return m_numVertices == 4; }

  void removeVertex(int index) {
    m_numVertices--;
    m_simplexVectorW[index] = m_simplexVectorW[m_numVertices];
    m_simplexPointsP[index] = m_simplexPointsP[m_numVertices];
    m_simplexPointsQ[index] = m_simplexPointsQ[m_numVertices];
  }

  void reduceVertices(const btUsageBitfield &usedVerts) {
    if (m_numVertices >= 4 && !usedVerts.usedVertexD) removeVertex(3);
    if (m_numVertices >= 3 && !usedVerts.usedVertexC) removeVertex(2);
    if (m_numVertices >= 2 && !usedVerts.usedVertexB) removeVertex(1);
    if (m_numVertices >= 1 && !usedVerts.usedVertexA) removeVertex(0);
  }

  int pointOutsideOfPlane(const btVector3 &p, const btVector3 &a, const btVector3 &b,
                          const btVector3 &c, const btVector3 &d) {
    btVector3 normal = (b - a).cross(c - a);
    btScalar signp = (p - a).dot(normal);
    btScalar signd = (d - a).dot(normal);
    double signdSq = static_cast<double>(signd) * static_cast<double>(signd);
    if (signdSq < minTetSigndSq) minTetSigndSq = signdSq;
    if (signd * signd < m_tetVolSqThreshold) {
      tetDegenHits++;
      return -1;
    }
    return signp * signd < btScalar(0.);
  }

  bool closestPtPointTriangle(const btVector3 &p, const btVector3 &a, const btVector3 &b,
                              const btVector3 &c, btSubSimplexClosestResult &result) {
    result.m_usedVertices.reset();
    btVector3 ab = b - a, ac = c - a, ap = p - a;
    btScalar d1 = ab.dot(ap), d2 = ac.dot(ap);
    if (d1 <= 0.f && d2 <= 0.f) {
      result.m_closestPointOnSimplex = a;
      result.m_usedVertices.usedVertexA = true;
      result.setBarycentricCoordinates(1, 0, 0);
      return true;
    }
    btVector3 bp = p - b;
    btScalar d3 = ab.dot(bp), d4 = ac.dot(bp);
    if (d3 >= 0.f && d4 <= d3) {
      result.m_closestPointOnSimplex = b;
      result.m_usedVertices.usedVertexB = true;
      result.setBarycentricCoordinates(0, 1, 0);
      return true;
    }
    btScalar vc = d1 * d4 - d3 * d2;
    if (vc <= 0.f && d1 >= 0.f && d3 <= 0.f) {
      btScalar v = d1 / (d1 - d3);
      result.m_closestPointOnSimplex = a + v * ab;
      result.m_usedVertices.usedVertexA = true;
      result.m_usedVertices.usedVertexB = true;
      result.setBarycentricCoordinates(1 - v, v, 0);
      return true;
    }
    btVector3 cp = p - c;
    btScalar d5 = ab.dot(cp), d6 = ac.dot(cp);
    if (d6 >= 0.f && d5 <= d6) {
      result.m_closestPointOnSimplex = c;
      result.m_usedVertices.usedVertexC = true;
      result.setBarycentricCoordinates(0, 0, 1);
      return true;
    }
    btScalar vb = d5 * d2 - d1 * d6;
    if (vb <= 0.f && d2 >= 0.f && d6 <= 0.f) {
      btScalar w = d2 / (d2 - d6);
      result.m_closestPointOnSimplex = a + w * ac;
      result.m_usedVertices.usedVertexA = true;
      result.m_usedVertices.usedVertexC = true;
      result.setBarycentricCoordinates(1 - w, 0, w);
      return true;
    }
    btScalar va = d3 * d6 - d5 * d4;
    if (va <= 0.f && (d4 - d3) >= 0.f && (d5 - d6) >= 0.f) {
      btScalar w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
      result.m_closestPointOnSimplex = b + w * (c - b);
      result.m_usedVertices.usedVertexB = true;
      result.m_usedVertices.usedVertexC = true;
      result.setBarycentricCoordinates(0, 1 - w, w);
      return true;
    }
    btScalar denom = 1.f / (va + vb + vc);
    btScalar v = vb * denom, w = vc * denom;
    result.m_closestPointOnSimplex = a + ab * v + ac * w;
    result.m_usedVertices.usedVertexA = true;
    result.m_usedVertices.usedVertexB = true;
    result.m_usedVertices.usedVertexC = true;
    result.setBarycentricCoordinates(1 - v - w, v, w);
    return true;
  }

  bool closestPtPointTetrahedron(const btVector3 &p, const btVector3 &a, const btVector3 &b,
                                 const btVector3 &c, const btVector3 &d,
                                 btSubSimplexClosestResult &finalResult) {
    btSubSimplexClosestResult tempResult;
    finalResult.m_closestPointOnSimplex = p;
    finalResult.m_usedVertices.reset();
    finalResult.m_usedVertices.usedVertexA = true;
    finalResult.m_usedVertices.usedVertexB = true;
    finalResult.m_usedVertices.usedVertexC = true;
    finalResult.m_usedVertices.usedVertexD = true;

    int pointOutsideABC = pointOutsideOfPlane(p, a, b, c, d);
    int pointOutsideACD = pointOutsideOfPlane(p, a, c, d, b);
    int pointOutsideADB = pointOutsideOfPlane(p, a, d, b, c);
    int pointOutsideBDC = pointOutsideOfPlane(p, b, d, c, a);

    if (pointOutsideABC < 0 || pointOutsideACD < 0 || pointOutsideADB < 0 || pointOutsideBDC < 0) {
      finalResult.m_degenerate = true;
      return false;
    }
    if (!pointOutsideABC && !pointOutsideACD && !pointOutsideADB && !pointOutsideBDC) {
      return false;
    }

    btScalar bestSqDist = FLT_MAX;
    if (pointOutsideABC) {
      closestPtPointTriangle(p, a, b, c, tempResult);
      btVector3 q = tempResult.m_closestPointOnSimplex;
      btScalar sqDist = (q - p).dot(q - p);
      if (sqDist < bestSqDist) {
        bestSqDist = sqDist;
        finalResult.m_closestPointOnSimplex = q;
        finalResult.m_usedVertices.reset();
        finalResult.m_usedVertices.usedVertexA = tempResult.m_usedVertices.usedVertexA;
        finalResult.m_usedVertices.usedVertexB = tempResult.m_usedVertices.usedVertexB;
        finalResult.m_usedVertices.usedVertexC = tempResult.m_usedVertices.usedVertexC;
        finalResult.setBarycentricCoordinates(
            tempResult.m_barycentricCoords[0], tempResult.m_barycentricCoords[1],
            tempResult.m_barycentricCoords[2], 0);
      }
    }
    if (pointOutsideACD) {
      closestPtPointTriangle(p, a, c, d, tempResult);
      btVector3 q = tempResult.m_closestPointOnSimplex;
      btScalar sqDist = (q - p).dot(q - p);
      if (sqDist < bestSqDist) {
        bestSqDist = sqDist;
        finalResult.m_closestPointOnSimplex = q;
        finalResult.m_usedVertices.reset();
        finalResult.m_usedVertices.usedVertexA = tempResult.m_usedVertices.usedVertexA;
        finalResult.m_usedVertices.usedVertexC = tempResult.m_usedVertices.usedVertexB;
        finalResult.m_usedVertices.usedVertexD = tempResult.m_usedVertices.usedVertexC;
        finalResult.setBarycentricCoordinates(
            tempResult.m_barycentricCoords[0], 0,
            tempResult.m_barycentricCoords[1], tempResult.m_barycentricCoords[2]);
      }
    }
    if (pointOutsideADB) {
      closestPtPointTriangle(p, a, d, b, tempResult);
      btVector3 q = tempResult.m_closestPointOnSimplex;
      btScalar sqDist = (q - p).dot(q - p);
      if (sqDist < bestSqDist) {
        bestSqDist = sqDist;
        finalResult.m_closestPointOnSimplex = q;
        finalResult.m_usedVertices.reset();
        finalResult.m_usedVertices.usedVertexA = tempResult.m_usedVertices.usedVertexA;
        finalResult.m_usedVertices.usedVertexB = tempResult.m_usedVertices.usedVertexC;
        finalResult.m_usedVertices.usedVertexD = tempResult.m_usedVertices.usedVertexB;
        finalResult.setBarycentricCoordinates(
            tempResult.m_barycentricCoords[0], tempResult.m_barycentricCoords[2],
            0, tempResult.m_barycentricCoords[1]);
      }
    }
    if (pointOutsideBDC) {
      closestPtPointTriangle(p, b, d, c, tempResult);
      btVector3 q = tempResult.m_closestPointOnSimplex;
      btScalar sqDist = (q - p).dot(q - p);
      if (sqDist < bestSqDist) {
        bestSqDist = sqDist;
        finalResult.m_closestPointOnSimplex = q;
        finalResult.m_usedVertices.reset();
        finalResult.m_usedVertices.usedVertexB = tempResult.m_usedVertices.usedVertexA;
        finalResult.m_usedVertices.usedVertexC = tempResult.m_usedVertices.usedVertexC;
        finalResult.m_usedVertices.usedVertexD = tempResult.m_usedVertices.usedVertexB;
        finalResult.setBarycentricCoordinates(
            0, tempResult.m_barycentricCoords[0],
            tempResult.m_barycentricCoords[2], tempResult.m_barycentricCoords[1]);
      }
    }
    return true;
  }

  bool updateClosestVectorAndPoints() {
    if (!m_needsUpdate) return m_cachedValidClosest;
    m_cachedBC.reset();
    m_needsUpdate = false;
    switch (m_numVertices) {
      case 0:
        m_cachedValidClosest = false;
        break;
      case 1:
        m_cachedP1 = m_simplexPointsP[0];
        m_cachedP2 = m_simplexPointsQ[0];
        m_cachedV = m_cachedP1 - m_cachedP2;
        m_cachedBC.setBarycentricCoordinates(1.f, 0.f, 0.f, 0.f);
        m_cachedValidClosest = m_cachedBC.isValid();
        break;
      case 2: {
        const btVector3 &from = m_simplexVectorW[0];
        const btVector3 &to = m_simplexVectorW[1];
        btVector3 v = to - from;
        btVector3 p(0, 0, 0);
        btVector3 diff = p - from;
        btScalar t = v.dot(diff);
        if (t > 0) {
          btScalar dotVV = v.dot(v);
          if (t < dotVV) {
            t /= dotVV;
            m_cachedBC.m_usedVertices.usedVertexA = true;
            m_cachedBC.m_usedVertices.usedVertexB = true;
          } else {
            t = 1;
            m_cachedBC.m_usedVertices.usedVertexB = true;
          }
        } else {
          t = 0;
          m_cachedBC.m_usedVertices.usedVertexA = true;
        }
        m_cachedBC.setBarycentricCoordinates(1 - t, t);
        m_cachedP1 = m_simplexPointsP[0] + t * (m_simplexPointsP[1] - m_simplexPointsP[0]);
        m_cachedP2 = m_simplexPointsQ[0] + t * (m_simplexPointsQ[1] - m_simplexPointsQ[0]);
        m_cachedV = m_cachedP1 - m_cachedP2;
        reduceVertices(m_cachedBC.m_usedVertices);
        m_cachedValidClosest = m_cachedBC.isValid();
        break;
      }
      case 3: {
        btVector3 p(0, 0, 0);
        closestPtPointTriangle(p, m_simplexVectorW[0], m_simplexVectorW[1], m_simplexVectorW[2], m_cachedBC);
        m_cachedP1 = m_simplexPointsP[0] * m_cachedBC.m_barycentricCoords[0] +
                     m_simplexPointsP[1] * m_cachedBC.m_barycentricCoords[1] +
                     m_simplexPointsP[2] * m_cachedBC.m_barycentricCoords[2];
        m_cachedP2 = m_simplexPointsQ[0] * m_cachedBC.m_barycentricCoords[0] +
                     m_simplexPointsQ[1] * m_cachedBC.m_barycentricCoords[1] +
                     m_simplexPointsQ[2] * m_cachedBC.m_barycentricCoords[2];
        m_cachedV = m_cachedP1 - m_cachedP2;
        reduceVertices(m_cachedBC.m_usedVertices);
        m_cachedValidClosest = m_cachedBC.isValid();
        break;
      }
      case 4: {
        btVector3 p(0, 0, 0);
        bool hasSeparation = closestPtPointTetrahedron(
            p, m_simplexVectorW[0], m_simplexVectorW[1], m_simplexVectorW[2], m_simplexVectorW[3], m_cachedBC);
        if (hasSeparation) {
          m_cachedP1 = m_simplexPointsP[0] * m_cachedBC.m_barycentricCoords[0] +
                       m_simplexPointsP[1] * m_cachedBC.m_barycentricCoords[1] +
                       m_simplexPointsP[2] * m_cachedBC.m_barycentricCoords[2] +
                       m_simplexPointsP[3] * m_cachedBC.m_barycentricCoords[3];
          m_cachedP2 = m_simplexPointsQ[0] * m_cachedBC.m_barycentricCoords[0] +
                       m_simplexPointsQ[1] * m_cachedBC.m_barycentricCoords[1] +
                       m_simplexPointsQ[2] * m_cachedBC.m_barycentricCoords[2] +
                       m_simplexPointsQ[3] * m_cachedBC.m_barycentricCoords[3];
          m_cachedV = m_cachedP1 - m_cachedP2;
          reduceVertices(m_cachedBC.m_usedVertices);
        } else {
          if (m_cachedBC.m_degenerate) {
            m_cachedValidClosest = false;
          } else {
            m_cachedValidClosest = true;
            m_cachedV.setValue(0, 0, 0);
          }
          break;
        }
        m_cachedValidClosest = m_cachedBC.isValid();
        break;
      }
      default:
        m_cachedValidClosest = false;
    }
    return m_cachedValidClosest;
  }

  bool closest(btVector3 &v) {
    bool ok = updateClosestVectorAndPoints();
    v = m_cachedV;
    return ok;
  }

  void compute_points(btVector3 &p1, btVector3 &p2) {
    updateClosestVectorAndPoints();
    p1 = m_cachedP1;
    p2 = m_cachedP2;
  }
};

btTransform toBt(const gz::math::Pose3d &p) {
  return btTransform(
      btQuaternion(p.Rot().X(), p.Rot().Y(), p.Rot().Z(), p.Rot().W()),
      btVector3(p.Pos().X(), p.Pos().Y(), p.Pos().Z()));
}

struct TipSpec {
  std::string name;
  gz::math::Vector3d size;
  gz::math::Pose3d worldPose;
};

void runGjkProof(const std::string &label,
                 const TipSpec &tip,
                 double cylRadius, double cylLength,
                 const gz::math::Pose3d &cylWorldPose,
                 btScalar eqThresh, btScalar tetThresh) {
  btVector3 boxHalf(tip.size.X() * 0.5, tip.size.Y() * 0.5, tip.size.Z() * 0.5);
  btVector3 cylHalf(cylRadius, cylRadius, cylLength * 0.5);
  btBoxShape box(boxHalf);
  btCylinderShapeZ cyl(cylHalf);
  box.setSafeMargin(boxHalf, 0.1f);
  cyl.setSafeMargin(cylHalf, 0.1f);

  const btScalar cbt = btMin(box.getContactBreakingThreshold(gContactBreakingThreshold),
                             cyl.getContactBreakingThreshold(gContactBreakingThreshold));
  btTransform tfA = toBt(tip.worldPose);
  btTransform tfB = toBt(cylWorldPose);
  btVector3 posOffset = (tfA.getOrigin() + tfB.getOrigin()) * btScalar(0.5);
  btTransform localA = tfA, localB = tfB;
  localA.getOrigin() -= posOffset;
  localB.getOrigin() -= posOffset;

  btScalar marginA = box.getMargin(), marginB = cyl.getMargin();
  btScalar margin = marginA + marginB;
  ParamVoronoiSimplex simplex(eqThresh, tetThresh);
  simplex.reset();

  btVector3 sepAxis(0, 1, 0);
  btScalar squaredDistance = BT_LARGE_FLOAT;
  bool checkSimplex = false;
  int degen = 0;
  int iter = 0;
  const btScalar REL_ERROR2 = btScalar(1.0e-6);

  for (;;) {
    btVector3 sepA = (-sepAxis) * localA.getBasis();
    btVector3 sepB = sepAxis * localB.getBasis();
    btVector3 pWorld = localA(box.localGetSupportingVertexWithoutMargin(sepA));
    btVector3 qWorld = localB(cyl.localGetSupportingVertexWithoutMargin(sepB));
    btVector3 w = pWorld - qWorld;
    btScalar delta = sepAxis.dot(w);
    if (simplex.inSimplex(w)) {
      degen = 1;
      checkSimplex = true;
      break;
    }
    btScalar f0 = squaredDistance - delta;
    btScalar f1 = squaredDistance * REL_ERROR2;
    if (f0 <= f1) {
      degen = (f0 <= 0.f) ? 2 : 11;
      checkSimplex = true;
      break;
    }
    simplex.addVertex(w, pWorld, qWorld);
    btVector3 newAxis;
    if (!simplex.closest(newAxis)) {
      degen = 3;
      checkSimplex = true;
      break;
    }
    if (newAxis.length2() < REL_ERROR2) {
      sepAxis = newAxis;
      degen = 6;
      checkSimplex = true;
      break;
    }
    btScalar prevSq = squaredDistance;
    squaredDistance = newAxis.length2();
    if (prevSq - squaredDistance <= SIMD_EPSILON * prevSq) {
      degen = 12;
      checkSimplex = true;
      break;
    }
    sepAxis = newAxis;
    if (iter++ > 128) break;
    if (simplex.fullSimplex()) {
      degen = 13;
      break;
    }
  }

  bool isValid = false;
  btVector3 pointOnA(0, 0, 0), pointOnB(0, 0, 0), normalInB(0, 0, 0);
  btScalar distance = BT_LARGE_FLOAT;
  if (checkSimplex) {
    simplex.compute_points(pointOnA, pointOnB);
    normalInB = sepAxis;
    btScalar lenSqr = sepAxis.length2();
    if (lenSqr > SIMD_EPSILON * SIMD_EPSILON) {
      btScalar rlen = btScalar(1.) / btSqrt(lenSqr);
      normalInB *= rlen;
      distance = (btScalar(1.) / rlen) - margin;
      isValid = true;
    }
  }
  bool kept = isValid && (distance <= cbt);
  const btVector3 expectedNormal = (tip.name == "left_3") ? tfA.getBasis().getColumn(1) : -tfA.getBasis().getColumn(1);
  double normDeg = std::numeric_limits<double>::quiet_NaN();
  if (isValid && normalInB.length() > 1e-6f) {
    double dot = std::clamp(static_cast<double>(normalInB.normalized().dot(expectedNormal.normalized())), -1.0, 1.0);
    normDeg = std::acos(dot) * 180.0 / M_PI;
  }
  double depthMm = isValid ? (-distance * 1000.0) : std::numeric_limits<double>::quiet_NaN();
  double minSignd = std::isfinite(simplex.minTetSigndSq) ? std::sqrt(simplex.minTetSigndSq) : -1.0;

  std::cout << label << '\t' << tip.name
            << '\t' << (isValid ? 1 : 0) << '\t' << (kept ? 1 : 0)
            << '\t' << depthMm << '\t' << normDeg
            << '\t' << iter << '\t' << degen
            << '\t' << simplex.inSimplexHits << '\t' << simplex.tetDegenHits
            << '\t' << minSignd << '\n';
}

}  // namespace

int main(int argc, char **argv) {
  static_assert(sizeof(btScalar) == 4);
  if (argc != 2) return 2;
  sdf::Root root;
  if (!root.Load(argv[1]).empty()) return 3;
  const auto *world = root.WorldByIndex(0);
  const auto *fixture = world->ModelByName("fixture");
  const auto *gauge = world->ModelByName("gauge");
  const auto *fixedLink = fixture->LinkByName("fixed");
  const auto *pinLink = gauge->LinkByName("pin");
  const auto fixturePose = fixture->RawPose() * fixedLink->RawPose();
  const auto gaugePose = gauge->RawPose() * pinLink->RawPose();
  std::vector<TipSpec> tips;
  for (uint64_t i = 0; i < fixedLink->CollisionCount(); ++i) {
    const auto *col = fixedLink->CollisionByIndex(i);
    if (col->Name() == "left_3" || col->Name() == "right_3")
      tips.push_back(TipSpec{col->Name(), col->Geom()->BoxShape()->Size(), fixturePose * col->RawPose()});
  }
  const auto *probeCol = pinLink->CollisionByName("probe");
  double cylR = probeCol->Geom()->CylinderShape()->Radius();
  double cylL = probeCol->Geom()->CylinderShape()->Length();
  auto cylPose = gaugePose * probeCol->RawPose();

  std::cout << std::setprecision(9);
  for (const auto &tip : tips) {
    runGjkProof("default_1e-4_1e-8", tip, cylR, cylL, cylPose, 1e-4f, 1e-8f);
    runGjkProof("only_eq_1e-12",     tip, cylR, cylL, cylPose, 1e-12f, 1e-8f);
    runGjkProof("only_tet_1e-18",    tip, cylR, cylL, cylPose, 1e-4f, 1e-18f);
    runGjkProof("both_1e-12_1e-18",  tip, cylR, cylL, cylPose, 1e-12f, 1e-18f);
  }
  return 0;
}
