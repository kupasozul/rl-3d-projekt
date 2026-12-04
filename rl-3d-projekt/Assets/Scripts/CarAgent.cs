using UnityEngine;
using Unity.MLAgents;
using Unity.MLAgents.Sensors;
using Unity.MLAgents.Actuators;

public class CarAgent : Agent
{
    [Header("Track References")]
    public Transform[] checkpoints;

    [Header("Speed Optimization Physics")]
    public float acceleration = 34f;
    public float maxSpeed = 26f;
    public float turnSpeed = 145f;
    public float brakeStrength = 24f;
    public float baseLateralGrip = 6.5f;

    private Rigidbody rb;
    private int nextCheckpointIndex;
    private float lapTimer;

    public override void Initialize()
    {
        rb = GetComponent<Rigidbody>();
    }

    public override void OnEpisodeBegin()
    {
        lapTimer = 0f;
        nextCheckpointIndex = 0;

        rb.linearVelocity = Vector3.zero;
        rb.angularVelocity = Vector3.zero;

        // Enyhén változó rajtpozíció és szög minden epizódban
        transform.localPosition = new Vector3(Random.Range(-6f, -3f), 0.5f, Random.Range(-17f, -14f));
        transform.localRotation = Quaternion.Euler(0f, 90f + Random.Range(-10f, 10f), 0f);
    }

    private void FixedUpdate()
    {
        lapTimer += Time.fixedDeltaTime;
        ApplyLateralFriction();
    }

    private void ApplyLateralFriction()
    {
        // Nagy sebességnél csökken az oldalsó tapadás, így az ágensnek meg kell tanulnia a féktávokat
        Vector3 localVel = transform.InverseTransformDirection(rb.linearVelocity);
        float speedRatio = Mathf.Clamp01(localVel.z / maxSpeed);
        float effectiveGrip = Mathf.Lerp(baseLateralGrip, baseLateralGrip * 0.32f, speedRatio);

        float lateralFriction = -localVel.x * effectiveGrip;
        rb.AddForce(transform.right * lateralFriction, ForceMode.Acceleration);
    }

    public override void CollectObservations(VectorSensor sensor)
    {
        // 1. Következő checkpoint iránya (3 érték)
        Transform cp1 = checkpoints[nextCheckpointIndex];
        Vector3 toCp1 = cp1.position - transform.position;
        sensor.AddObservation(transform.InverseTransformDirection(toCp1.normalized));

        // 2. Második következő checkpoint iránya - előretekintés a kanyarokra (3 érték)
        Transform cp2 = checkpoints[(nextCheckpointIndex + 1) % checkpoints.Length];
        Vector3 toCp2 = cp2.position - transform.position;
        sensor.AddObservation(transform.InverseTransformDirection(toCp2.normalized));

        // 3. Normalizált távolság a következő kaputól (1 érték)
        sensor.AddObservation(Mathf.Clamp01(toCp1.magnitude / 35f));

        // 4. Lokális sebességvektor (3 érték)
        Vector3 localVel = transform.InverseTransformDirection(rb.linearVelocity);
        sensor.AddObservation(localVel / maxSpeed);

        // 5. Kanyarodási szögsebesség (1 érték -> összesen 11 érték + RaySensor)
        sensor.AddObservation(rb.angularVelocity.y / 5f);
    }

    public override void OnActionReceived(ActionBuffers actions)
    {
        // 3 dimenziós folytonos akciótér [-1, 1] intervallumból
        float steerInput = Mathf.Clamp(actions.ContinuousActions[0], -1f, 1f);
        float throttleInput = Mathf.Clamp(actions.ContinuousActions[1], -1f, 1f);
        float brakeInput = Mathf.Clamp(actions.ContinuousActions[2], -1f, 1f);

        float throttle = (throttleInput + 1f) * 0.5f;
        if (rb.linearVelocity.magnitude < maxSpeed)
        {
            rb.AddForce(transform.forward * throttle * acceleration, ForceMode.Acceleration);
        }

        float brake = (brakeInput + 1f) * 0.5f;
        if (brake > 0.05f)
        {
            rb.AddForce(-rb.linearVelocity * brake * brakeStrength * Time.fixedDeltaTime, ForceMode.VelocityChange);
        }

        float speedFactor = Mathf.Clamp01(rb.linearVelocity.magnitude / 3f);
        float turn = steerInput * turnSpeed * speedFactor * Time.fixedDeltaTime;
        rb.MoveRotation(rb.rotation * Quaternion.Euler(0f, turn, 0f));

        // Jutalmak: cél irányú sebesség jutalmazása + időbüntetés a gyors köridőért
        Vector3 dirToNext = (checkpoints[nextCheckpointIndex].position - transform.position).normalized;
        float velocityTowardsTarget = Vector3.Dot(rb.linearVelocity, dirToNext);
        AddReward(velocityTowardsTarget * 0.0012f);
        AddReward(-0.003f);

        if (transform.localPosition.y < 0f)
        {
            AddReward(-1.0f);
            EndEpisode();
        }
    }

    private void OnTriggerEnter(Collider other)
    {
        if (other.CompareTag("Checkpoint"))
        {
            if (other.transform == checkpoints[nextCheckpointIndex])
            {
                AddReward(0.4f);
                nextCheckpointIndex++;

                // Kör teljesítése esetén köridő-alapú bónusz
                if (nextCheckpointIndex >= checkpoints.Length)
                {
                    nextCheckpointIndex = 0;
                    float speedBonus = Mathf.Clamp(18f - lapTimer, 0f, 10f) * 0.3f;
                    AddReward(1.5f + speedBonus);
                    lapTimer = 0f;
                }
            }
            else
            {
                AddReward(-0.5f);
                EndEpisode();
            }
        }
    }

    private void OnCollisionEnter(Collision collision)
    {
        if (collision.gameObject.CompareTag("Wall"))
        {
            AddReward(-1.0f);
            EndEpisode();
        }
    }

    public override void Heuristic(in ActionBuffers actionsOut)
    {
        var continuousActions = actionsOut.ContinuousActions;
        var keyboard = UnityEngine.InputSystem.Keyboard.current;

        // No keyboard connected (e.g. headless training): coast with no throttle, no brake
        if (keyboard == null)
        {
            continuousActions[0] = 0f;
            continuousActions[1] = -1f;
            continuousActions[2] = -1f;
            return;
        }

        float steer = 0f;
        if (keyboard.aKey.isPressed || keyboard.leftArrowKey.isPressed) steer -= 1f;
        if (keyboard.dKey.isPressed || keyboard.rightArrowKey.isPressed) steer += 1f;

        continuousActions[0] = steer;
        continuousActions[1] = keyboard.wKey.isPressed || keyboard.upArrowKey.isPressed ? 1f : -1f;
        continuousActions[2] = keyboard.spaceKey.isPressed || keyboard.sKey.isPressed ? 1f : -1f;
    }
}