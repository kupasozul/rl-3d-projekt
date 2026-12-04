using UnityEngine;
using Unity.MLAgents;
using Unity.MLAgents.Sensors;
using Unity.MLAgents.Actuators;

public class CarAgent : Agent
{
    [Header("Track References")]
    public Transform[] checkpoints;

    [Header("Realistic Driving Physics")]
    public float acceleration = 24f;
    public float maxSpeed = 19f;
    [UnityEngine.Serialization.FormerlySerializedAs("turnSpeed")]
    [Tooltip("Maximum yaw rate (deg/s) at full steering lock.")]
    public float maxTurnSpeed = 125f;
    [Tooltip("Braking deceleration (m/s^2) at full brake.")]
    public float brakeStrength = 28f;
    [Tooltip("Sideways tire grip at low speed.")]
    public float baseLateralGrip = 7.5f;
    [Tooltip("Sideways tire grip at max speed or under heavy braking.")]
    public float minLateralGrip = 3.0f;

    [Header("Progressive Steering")]
    [Tooltip("How fast the steering input builds up / returns (full lock per second).")]
    public float steerResponse = 3.5f;
    [Tooltip("Forward speed (m/s) at which full steering authority is reached. Below it, steering fades to zero at standstill.")]
    public float fullSteerSpeed = 4f;
    [Tooltip("Steering multiplier at max speed (stability).")]
    [Range(0.3f, 1f)] public float highSpeedSteerFactor = 0.7f;

    [Header("Visual - Wheels")]
    [Tooltip("Spinning transforms of the wheels (FL, FR, RL, RR). They rotate around local X.")]
    public Transform[] wheelSpinners;
    [Tooltip("Steering pivots of the front wheels (FL, FR). They rotate around local Y.")]
    public Transform[] frontWheelSteerPivots;
    public float wheelRadius = 0.28f;
    public float maxVisualSteerAngle = 28f;

    [Header("Visual - Body Motion")]
    [Tooltip("Parent of the body meshes (chassis, cockpit, wing, brake lights). Wheels must NOT be under it.")]
    public Transform bodyVisual;
    public float rollPerLateralG = 2.5f;
    public float pitchPerLongitudinalG = 2.0f;
    public float maxBodyAngle = 4f;
    public float bodyMotionSmoothing = 6f;

    [Header("Visual - Brake Lights")]
    public Renderer[] brakeLightRenderers;
    [ColorUsage(false, true)] public Color brakeLightOffEmission = new Color(0.25f, 0f, 0f);
    [ColorUsage(false, true)] public Color brakeLightOnEmission = new Color(6f, 0.15f, 0.1f);
    public float brakeLightThreshold = 0.1f;

    [Header("Visual - Skid Marks")]
    public TrailRenderer[] skidTrails;
    [Tooltip("Brake amount (0-1) above which skid marks appear while moving fast enough.")]
    public float skidBrakeThreshold = 0.5f;
    [Tooltip("Sideways slip speed (m/s) above which skid marks appear.")]
    public float skidSlipThreshold = 2.0f;
    public float skidMinSpeed = 4f;

    private Rigidbody rb;
    private int nextCheckpointIndex;
    private float lapTimer;

    // Driving state
    private float currentSteer;
    private float currentBrake;
    private float yawRateDeg;
    private float prevForwardSpeed;
    private float longitudinalAccel;

    // Visual state
    private float wheelSpinAngle;
    private float bodyRoll;
    private float bodyPitch;
    private bool brakeLightsOn;
    private MaterialPropertyBlock brakeLightBlock;
    private static readonly int EmissionColorId = Shader.PropertyToID("_EmissionColor");

    public override void Initialize()
    {
        rb = GetComponent<Rigidbody>();
        brakeLightBlock = new MaterialPropertyBlock();
        SetBrakeLights(false, true);
    }

    public override void OnEpisodeBegin()
    {
        lapTimer = 0f;
        nextCheckpointIndex = 0;

        rb.linearVelocity = Vector3.zero;
        rb.angularVelocity = Vector3.zero;

        currentSteer = 0f;
        currentBrake = 0f;
        yawRateDeg = 0f;
        prevForwardSpeed = 0f;
        longitudinalAccel = 0f;
        bodyRoll = 0f;
        bodyPitch = 0f;

        // Enyhén változó rajtpozíció és szög minden epizódban
        transform.localPosition = new Vector3(Random.Range(-6f, -3f), 0.5f, Random.Range(-17f, -14f));
        transform.localRotation = Quaternion.Euler(0f, 90f + Random.Range(-10f, 10f), 0f);

        // Teleport után ne húzzon csíkot a pálya felett
        if (skidTrails != null)
        {
            foreach (var trail in skidTrails)
            {
                if (trail == null) continue;
                trail.emitting = false;
                trail.Clear();
            }
        }
        SetBrakeLights(false, true);
    }

    private void FixedUpdate()
    {
        lapTimer += Time.fixedDeltaTime;
        ApplyLateralFriction();

        float forwardSpeed = transform.InverseTransformDirection(rb.linearVelocity).z;
        longitudinalAccel = (forwardSpeed - prevForwardSpeed) / Time.fixedDeltaTime;
        prevForwardSpeed = forwardSpeed;
    }

    private void Update()
    {
        UpdateVisuals(Time.deltaTime);
    }

    private void UpdateVisuals(float dt)
    {
        if (rb == null) return;

        Vector3 localVel = transform.InverseTransformDirection(rb.linearVelocity);

        // Kerekek forgása a haladási sebesség alapján
        if (wheelSpinners != null && wheelRadius > 0f)
        {
            wheelSpinAngle += localVel.z / wheelRadius * Mathf.Rad2Deg * dt;
            wheelSpinAngle %= 360f;
            Quaternion spin = Quaternion.Euler(wheelSpinAngle, 0f, 0f);
            foreach (var w in wheelSpinners)
                if (w != null) w.localRotation = spin;
        }

        // Első kerekek kormányzása a simított kormányszöggel
        if (frontWheelSteerPivots != null)
        {
            Quaternion steer = Quaternion.Euler(0f, currentSteer * maxVisualSteerAngle, 0f);
            foreach (var p in frontWheelSteerPivots)
                if (p != null) p.localRotation = steer;
        }

        // Karosszéria dőlés (kanyar) és bólintás (fékezés/gyorsítás)
        if (bodyVisual != null)
        {
            const float g = 9.81f;
            float lateralAccel = yawRateDeg * Mathf.Deg2Rad * localVel.z;
            float targetRoll = Mathf.Clamp(lateralAccel / g * rollPerLateralG, -maxBodyAngle, maxBodyAngle);
            float targetPitch = Mathf.Clamp(-longitudinalAccel / g * pitchPerLongitudinalG, -maxBodyAngle, maxBodyAngle);
            float k = 1f - Mathf.Exp(-bodyMotionSmoothing * dt);
            bodyRoll = Mathf.Lerp(bodyRoll, targetRoll, k);
            bodyPitch = Mathf.Lerp(bodyPitch, targetPitch, k);
            bodyVisual.localRotation = Quaternion.Euler(bodyPitch, 0f, bodyRoll);
        }

        // Féklámpák
        SetBrakeLights(currentBrake > brakeLightThreshold, false);

        // Féknyomok: erős fékezés vagy oldalcsúszás esetén
        if (skidTrails != null)
        {
            float speed = rb.linearVelocity.magnitude;
            bool hardBraking = currentBrake > skidBrakeThreshold && speed > skidMinSpeed;
            bool sliding = Mathf.Abs(localVel.x) > skidSlipThreshold && speed > skidMinSpeed * 0.5f;
            bool emit = hardBraking || sliding;
            foreach (var trail in skidTrails)
                if (trail != null && trail.emitting != emit) trail.emitting = emit;
        }
    }

    private void SetBrakeLights(bool on, bool force)
    {
        if (brakeLightRenderers == null || brakeLightBlock == null) return;
        if (!force && on == brakeLightsOn) return;
        brakeLightsOn = on;

        foreach (var r in brakeLightRenderers)
        {
            if (r == null) continue;
            r.GetPropertyBlock(brakeLightBlock);
            brakeLightBlock.SetColor(EmissionColorId, on ? brakeLightOnEmission : brakeLightOffEmission);
            r.SetPropertyBlock(brakeLightBlock);
        }
    }

    private void ApplyLateralFriction()
    {
        // Nagy sebességnél vagy erős fékezésnél csökken az oldalsó tapadás: túl gyors kanyarbemenetnél
        // a lendület kifelé viszi az autót, így az ágensnek meg kell tanulnia kanyar előtt fékezni
        Vector3 localVel = transform.InverseTransformDirection(rb.linearVelocity);
        float speedRatio = Mathf.Clamp01(Mathf.Abs(localVel.z) / maxSpeed);
        float heavyBrake = Mathf.InverseLerp(0.5f, 1f, currentBrake);
        float gripLoss = Mathf.Max(speedRatio, heavyBrake);
        float effectiveGrip = Mathf.Lerp(baseLateralGrip, minLateralGrip, gripLoss);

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

        // Fékezés: állandó lassulás (m/s^2), így a féktáv a sebesség négyzetével nő
        float brake = (brakeInput + 1f) * 0.5f;
        currentBrake = brake;
        if (brake > 0.05f)
        {
            Vector3 planarVel = Vector3.ProjectOnPlane(rb.linearVelocity, Vector3.up);
            float planarSpeed = planarVel.magnitude;
            if (planarSpeed > 0.01f)
            {
                float deltaV = Mathf.Min(brake * brakeStrength * Time.fixedDeltaTime, planarSpeed);
                rb.AddForce(-planarVel / planarSpeed * deltaV, ForceMode.VelocityChange);
            }
        }

        // Fokozatos kormányzás: a kormányszög nem ugrik, hanem felépül / visszaáll
        currentSteer = Mathf.MoveTowards(currentSteer, steerInput, steerResponse * Time.fixedDeltaTime);

        // Sebességfüggő kormányzás: álló helyzetben nincs fordulás, lassú hajtűben teljes,
        // nagy sebességnél stabilitás miatt csökkentett
        float forwardSpeed = transform.InverseTransformDirection(rb.linearVelocity).z;
        float absForward = Mathf.Abs(forwardSpeed);
        float lowSpeedFactor = fullSteerSpeed > 0f ? Mathf.Clamp01(absForward / fullSteerSpeed) : 1f;
        float highSpeedT = Mathf.Clamp01((absForward - fullSteerSpeed) / Mathf.Max(0.01f, maxSpeed - fullSteerSpeed));
        float highSpeedFactor = Mathf.Lerp(1f, highSpeedSteerFactor, highSpeedT);
        float direction = forwardSpeed >= 0f ? 1f : -1f;

        float turn = currentSteer * maxTurnSpeed * lowSpeedFactor * highSpeedFactor * direction * Time.fixedDeltaTime;
        yawRateDeg = turn / Time.fixedDeltaTime;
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