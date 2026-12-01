Shader "Hidden/SynthCapture/IdMask"
{
    // Writes a flat, unlit colour straight to the render target.
    // _IdColor is set from script with SetVector (never SetColor) so that Unity
    // performs no gamma/linear conversion on it. Combined with a non-sRGB render
    // texture this means the byte you write is the byte you read back.
    Properties
    {
        _IdColor ("Id Color", Vector) = (0, 0, 0, 1)
    }

    SubShader
    {
        Tags { "RenderType" = "Opaque" "RenderPipeline" = "UniversalPipeline" "Queue" = "Geometry" }

        Pass
        {
            Name "IdMask"
            Tags { "LightMode" = "UniversalForward" }

            ZWrite On
            ZTest LEqual
            Cull Back
            Blend Off

            HLSLPROGRAM
            #pragma vertex vert
            #pragma fragment frag
            #pragma target 2.0

            #include "Packages/com.unity.render-pipelines.universal/ShaderLibrary/Core.hlsl"

            CBUFFER_START(UnityPerMaterial)
                float4 _IdColor;
            CBUFFER_END

            struct Attributes
            {
                float4 positionOS : POSITION;
            };

            struct Varyings
            {
                float4 positionCS : SV_POSITION;
            };

            Varyings vert(Attributes input)
            {
                Varyings output;
                output.positionCS = TransformObjectToHClip(input.positionOS.xyz);
                return output;
            }

            half4 frag(Varyings input) : SV_Target
            {
                return half4(_IdColor.r, _IdColor.g, _IdColor.b, 1.0);
            }
            ENDHLSL
        }
    }

    Fallback Off
}
