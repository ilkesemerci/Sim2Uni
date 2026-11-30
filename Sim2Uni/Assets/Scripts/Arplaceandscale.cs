// AR Foundation: tap a detected plane to place the model, pinch to scale.
// Put on the XR Origin (or any object). Assign the ARRaycastManager (on XR Origin)
// and `content` = the same transform you gave OpenSimBridge as `root`.
// Player Settings > Active Input Handling must be "Input Manager (Old)" or "Both".
using System.Collections.Generic;
using UnityEngine;
using UnityEngine.EventSystems;
using UnityEngine.XR.ARFoundation;
using UnityEngine.XR.ARSubsystems;

public class ARPlaceAndScale : MonoBehaviour
{
    public ARRaycastManager raycastManager;
    public Transform content;
    public float startScale = 0.25f, minScale = 0.03f, maxScale = 1.5f;

    static readonly List<ARRaycastHit> hits = new List<ARRaycastHit>();
    bool placed;

    void Start()
    {
        content.localScale = Vector3.one * startScale;
        content.gameObject.SetActive(false);
    }

    void Update()
    {
        if (Input.touchCount == 1)
        {
            Touch t = Input.GetTouch(0);
            if (t.phase != TouchPhase.Began) return;
            if (EventSystem.current != null && EventSystem.current.IsPointerOverGameObject(t.fingerId)) return;
            if (raycastManager.Raycast(t.position, hits, TrackableType.PlaneWithinPolygon))
            {
                content.position = hits[0].pose.position;   // feet land on the plane
                if (!placed) { content.gameObject.SetActive(true); placed = true; }
            }
        }
        else if (Input.touchCount == 2 && placed)
        {
            Touch a = Input.GetTouch(0), b = Input.GetTouch(1);
            float prev = ((a.position - a.deltaPosition) - (b.position - b.deltaPosition)).magnitude;
            float cur = (a.position - b.position).magnitude;
            if (prev > 1f)
            {
                float s = Mathf.Clamp(content.localScale.x * cur / prev, minScale, maxScale);
                content.localScale = Vector3.one * s;
            }
        }
    }
}