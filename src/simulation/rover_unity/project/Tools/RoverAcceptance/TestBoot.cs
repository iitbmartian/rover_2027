using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

public static class TestBoot
{
    public static void Run()
    {
        var scene = EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);

        var ground = GameObject.CreatePrimitive(PrimitiveType.Cube);
        ground.name = "Ground";
        ground.transform.localScale = new Vector3(400f, 1f, 400f);
        ground.transform.position = new Vector3(0f, -0.5f, 0f);

        var prefab = AssetDatabase.LoadAssetAtPath<GameObject>("Assets/PreFabs/urdf_full_withdifferential_coupled.prefab");
        var rover = (GameObject)PrefabUtility.InstantiatePrefab(prefab);

        float minY = float.PositiveInfinity;
        foreach (var r in rover.GetComponentsInChildren<Renderer>()) minY = Mathf.Min(minY, r.bounds.min.y);
        rover.transform.position += Vector3.up * (0.01f - minY);
        Debug.Log($"[TestBoot] rover lowest renderer at {minY:F3}, lifted");

        new GameObject("Tester").AddComponent<RoverAcceptance>();

        EditorSceneManager.SaveScene(scene, "Assets/Test/Flat.unity");
        EditorApplication.EnterPlaymode();
    }
}
