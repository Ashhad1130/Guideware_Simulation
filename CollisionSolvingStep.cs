using System.Collections;
using System.Collections.Generic;
using UnityEngine;
using UnityEngine.Assertions;

namespace GuidewireSim
{
    /**
     * This class implements the collision solving that is part of the constraint solving step.
     */
    public class CollisionSolvingStep : MonoBehaviour
    {
        MathHelper mathHelper; //!< The component MathHelper that provides math related helper functions.
        CollisionHandler collisionHandler; //!< The component CollisionHandler that tracks all collisions.

        Vector3 deltaPosition = new Vector3(); //!< The correction of @p spherePositionPrediction in method SolveCollisionConstraint().
        Vector3 initialPositionPrediction = new Vector3();

        float sphereRadius = 5f; //!< The radius of a sphere of the guidewire.
        [SerializeField] float collisionMargin = 0.1f; /**< A margin by which a colliding element of the guidewire is set away from the object
                                                        *   colliding with in the direction of the normal.
                                                        *   @note Without this margin, the colliding element of the guidewire (e.g. a sphere) is
                                                        *   corrected such that its surface exactly touches the object colliding with, which
                                                        *   results in the guidewire still penetrating the object.
                                                        */
        [Range(0.00001f, 1f)] [SerializeField] float collisionStiffness = 0.25f; //!< The collision constraint stiffness parameter.

        [Header("Centerline Collision (preferred)")]
        [Tooltip("When true, computes collisions against a vessel centerline (fast, deterministic). When false, uses Unity contacts registered in CollisionHandler.")]
        [SerializeField] bool useCenterlineCollision = true;
        [SerializeField] VesselCenterline vesselCenterline; //!< Reference to vessel centerline definition.
        [Tooltip("Draw debug vectors for the first solver step.")]
        [SerializeField] bool drawDebug = false;

        [HideInInspector] public Vector3[] lastDisplacementVectors; //!< Per-sphere displacement suggestion computed from centerline.

        private void Awake()
        {
            mathHelper = GetComponent<MathHelper>();
            Assert.IsNotNull(mathHelper);

            collisionHandler = GetComponent<CollisionHandler>();
            Assert.IsNotNull(collisionHandler);
        }

        /**
         * Is responsible for executing one iteration of the constraint solving step for the collision constraint
         * of each collision of this frame.
         * @param spherePositionPredictions The prediction of the position at the current frame of each sphere (in this case of the last frame).
         * @param solverStep The current iteration of the constraint solving step.
         * @param constraintSolverSteps The total number of solver steps of the constraint solving step.
         */
        public void SolveCollisionConstraints(Vector3[] spherePositionPredictions, int solverStep, int constraintSolverSteps)
        {
            if (useCenterlineCollision && vesselCenterline != null)
            {
                EnsureDisplacementBuffer(spherePositionPredictions.Length);

                for (int i = 0; i < spherePositionPredictions.Length; i++)
                {
                    Vector3 p = spherePositionPredictions[i];
                    Vector3 closest;
                    Vector3 radialNormal;
                    float vesselRadiusAtPoint;
                    bool ok = vesselCenterline.FindClosest(p, out closest, out radialNormal, out vesselRadiusAtPoint);
                    if (!ok)
                    {
                        lastDisplacementVectors[i] = Vector3.zero;
                        continue;
                    }

                    float radialDist = Vector3.Distance(p, closest);
                    float allowed = Mathf.Max(0f, vesselRadiusAtPoint - sphereRadius - collisionMargin);
                    float penetration = radialDist - allowed;

                    if (penetration > 0f && radialNormal.sqrMagnitude > 1e-10f)
                    {
                        Vector3 normal = radialNormal.normalized;
                        Vector3 correction = -penetration * normal;
                        lastDisplacementVectors[i] = correction;

                        if (drawDebug && solverStep == 0)
                        {
                            Debug.DrawLine(closest, closest + normal * vesselRadiusAtPoint, Color.blue, 1f);
                            DebugExtension.DrawPoint(p, Color.white);
                            DebugExtension.DrawPoint(closest, Color.yellow);
                        }

                        // Apply a portion each iteration for stability
                        spherePositionPredictions[i] += collisionStiffness * correction;
                        if (solverStep == constraintSolverSteps - 1)
                        {
                            // On the last iteration, nudge towards the exact target a bit more
                            spherePositionPredictions[i] += (1f - collisionStiffness) * 0.1f * correction;
                            DebugExtension.DrawPoint(spherePositionPredictions[i], Color.red);
                        }
                    }
                    else
                    {
                        lastDisplacementVectors[i] = Vector3.zero;
                    }
                }
            }
            else
            {
                // Legacy: use Unity contacts captured this frame.
                for (int collisionIndex = 0; collisionIndex < collisionHandler.registeredCollisions.Count; collisionIndex++)
                {
                    CollisionPair collisionPair = collisionHandler.registeredCollisions[collisionIndex];
                    int sphereID = collisionPair.sphereID;
                    Vector3 spherePositionPrediction = spherePositionPredictions[sphereID];

                    SolveCollisionConstraint(spherePositionPrediction, collisionPair.contactPoint, collisionPair.collisionNormal,
                                             solverStep, out deltaPosition);
                    CorrectCollisionPredictions(sphereID, spherePositionPredictions, solverStep, constraintSolverSteps);
                }
            }
        }

        /**
         * Solves the collision constraint for one collision that occured this frame.
         * @param spherePositionPredictions The prediction of the position at the current frame of each sphere (in this case of the last frame).
         * @param contactPoint The contact point of the collision.
         * @param collisionNormal The normal of the collision.
         * @param solverStep The current iteration of the constraint solving step.
         * @attention Current calculation of the normal only works for spheres.
         */
        private void SolveCollisionConstraint(Vector3 spherePositionPrediction, Vector3 contactPoint, Vector3 collisionNormal,
                                             int solverStep, out Vector3 deltaPosition)
        {
            if (solverStep == 0)
            {
                DrawCollisionInformation(spherePositionPrediction, contactPoint, collisionNormal);
            }

            deltaPosition = CalculateDeltaPosition(spherePositionPrediction, contactPoint, collisionNormal);
        }

        /**
         * Draws the contact point, collision normal, and displacement corrections into the scene of the collision that occured.
         * @param spherePositionPrediction The position prediction of the sphere that collided.
         * @param contactPoint The contact point of the collision.
         * @param collisionNormal The normal of the collision.
         */
        private void DrawCollisionInformation(Vector3 spherePositionPrediction, Vector3 contactPoint, Vector3 collisionNormal)
        {
            Debug.DrawLine(contactPoint, contactPoint + 10f * collisionNormal, Color.blue, 2f);
            DebugExtension.DrawPoint(spherePositionPrediction, Color.white);
            DebugExtension.DrawPoint(contactPoint, Color.yellow);
        }

        /**
         * Calculates the displacement of the collision constraint.
         * @param spherePositionPredictions The prediction of the position at the current frame of each sphere (in this case of the last frame).
         * @param closestSurfacePoint The contact point of the collision.
         * @param normalVector The collision normal.
         * @return The delta position, i.e. the calculated displacement.
         */
        private Vector3 CalculateDeltaPosition(Vector3 spherePositionPrediction, Vector3 closestSurfacePoint, Vector3 normalVector)
        {
            return - (spherePositionPrediction - sphereRadius * normalVector - closestSurfacePoint - collisionMargin * normalVector);
        }

        /**
         * Corrects the position prediction of the sphere of @p sphereIndex with the calculated displacement.
         * @param sphereIndex The sphere ID of the colliding sphere.
         * @param spherePositionPredictions The prediction of the position at the current frame of each sphere (in this case of the last frame).
         * @param solverStep The current iteration of the constraint solving step.
         * @param constraintSolverSteps The total number of solver steps of the constraint solving step.
         */
        private void CorrectCollisionPredictions(int sphereIndex, Vector3[] spherePositionPredictions, int solverStep, int constraintSolverSteps)
        {
            Assert.IsTrue(sphereIndex >= 0);

            if (solverStep == 0)
            {
                initialPositionPrediction = spherePositionPredictions[sphereIndex];
            }

            spherePositionPredictions[sphereIndex] += collisionStiffness * deltaPosition;

            if (solverStep == constraintSolverSteps - 1)
            {
                DebugExtension.DrawPoint(spherePositionPredictions[sphereIndex], Color.red);
            }
        }

        private void EnsureDisplacementBuffer(int count)
        {
            if (lastDisplacementVectors == null || lastDisplacementVectors.Length != count)
            {
                lastDisplacementVectors = new Vector3[count];
            }
        }
    }
}
