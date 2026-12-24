using System;
using System.CodeDom.Compiler;
using System.Diagnostics;
using System.Runtime.InteropServices;

[assembly: GeneratedCode("ClangSharp", "23.1.5.0")]

namespace EspLego.Native;

public partial struct EspPipeline
{
}

public partial struct EspState
{
    [NativeTypeName("int64_t")]
    public long t_us;

    public float x;

    public float y;

    public float hdg;

    [NativeTypeName("int32_t")]
    public int on;

    [NativeTypeName("int32_t")]
    public int unsure;

    [NativeTypeName("int32_t")]
    public int sure;

    [NativeTypeName("int32_t")]
    public int stationary;

    public float speed_cms;

    public float level;

    public float heading_deg;

    public float reserved0;

    [NativeTypeName("uint32_t")]
    public uint layout_version;

    [NativeTypeName("uint32_t")]
    public uint geometry_stamp;

    [NativeTypeName("int32_t")]
    public int located_route;

    [NativeTypeName("int32_t")]
    public int frozen;
}

public partial struct EspSegment
{
    [NativeTypeName("int64_t")]
    public long t_start_us;

    [NativeTypeName("int32_t")]
    public int type;

    [NativeTypeName("int32_t")]
    public int pieces;

    public float angle_deg;

    public float mean_rate_dps;

    public float duration_s;

    public float radius_cm;

    [NativeTypeName("int32_t")]
    public int kink;

    [NativeTypeName("int32_t")]
    public int wide;
}

public static unsafe partial class EspTracking
{
    [DllImport("esplego_tracking", CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
    public static extern EspPipeline* esp_pipeline_new();

    [DllImport("esplego_tracking", CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
    public static extern void esp_pipeline_free(EspPipeline* h);

    [DllImport("esplego_tracking", CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
    public static extern void esp_set_calibration(EspPipeline* h, [NativeTypeName("const float *")] float* bias, [NativeTypeName("const float *")] float* up);

    [DllImport("esplego_tracking", CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
    public static extern void esp_feed(EspPipeline* h, [NativeTypeName("int64_t")] long t_us, float gx, float gy, float gz, float ax, float ay, float az);

    [DllImport("esplego_tracking", CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
    public static extern void esp_set_drive(EspPipeline* h, [NativeTypeName("int32_t")] int known, [NativeTypeName("int32_t")] int pct, float level);

    [DllImport("esplego_tracking", CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
    [return: NativeTypeName("int32_t")]
    public static extern int esp_load_layout(EspPipeline* h, [NativeTypeName("const char *")] sbyte* utf8);

    [DllImport("esplego_tracking", CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
    [return: NativeTypeName("char *")]
    public static extern sbyte* esp_save_layout(EspPipeline* h);

    [DllImport("esplego_tracking", CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
    [return: NativeTypeName("char *")]
    public static extern sbyte* esp_geometry_json(EspPipeline* h);

    [DllImport("esplego_tracking", CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
    [return: NativeTypeName("int32_t")]
    public static extern int esp_state(EspPipeline* h, EspState* @out);

    [DllImport("esplego_tracking", CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
    [return: NativeTypeName("int32_t")]
    public static extern int esp_segment_count(EspPipeline* h);

    [DllImport("esplego_tracking", CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
    [return: NativeTypeName("int32_t")]
    public static extern int esp_segment(EspPipeline* h, [NativeTypeName("int32_t")] int i, EspSegment* @out);

    [DllImport("esplego_tracking", CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
    [return: NativeTypeName("int32_t")]
    public static extern int esp_replay_file(EspPipeline* h, [NativeTypeName("const char *")] sbyte* path_utf8, float every_s, [NativeTypeName("EspReplayCallback")] delegate* unmanaged[Cdecl]<void*, EspState*, void> cb, void* user);

    [DllImport("esplego_tracking", CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
    [return: NativeTypeName("char *")]
    public static extern sbyte* esp_photo_map([NativeTypeName("const uint8_t *")] byte* rgba, [NativeTypeName("int32_t")] int w, [NativeTypeName("int32_t")] int h, [NativeTypeName("const char *")] sbyte* hints_utf8);

    [DllImport("esplego_tracking", CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
    [return: NativeTypeName("char *")]
    public static extern sbyte* esp_photo_map_file([NativeTypeName("const uint8_t *")] byte* data, [NativeTypeName("int32_t")] int len, [NativeTypeName("const char *")] sbyte* hints_utf8);

    [DllImport("esplego_tracking", CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
    public static extern void esp_free(void* p);
}

/// <summary>Defines the type of a member as it was used in the native signature.</summary>
[AttributeUsage(AttributeTargets.Struct | AttributeTargets.Enum | AttributeTargets.Property | AttributeTargets.Field | AttributeTargets.Parameter | AttributeTargets.ReturnValue, AllowMultiple = false, Inherited = true)]
[Conditional("DEBUG")]
internal sealed partial class NativeTypeNameAttribute : Attribute
{
    private readonly string _name;

    /// <summary>Initializes a new instance of the <see cref="NativeTypeNameAttribute" /> class.</summary>
    /// <param name="name">The name of the type that was used in the native signature.</param>
    public NativeTypeNameAttribute(string name)
    {
        _name = name;
    }

    /// <summary>Gets the name of the type that was used in the native signature.</summary>
    public string Name => _name;
}

/// <summary>Defines the annotation found in a native declaration.</summary>
[AttributeUsage(AttributeTargets.Struct | AttributeTargets.Enum | AttributeTargets.Property | AttributeTargets.Field | AttributeTargets.Parameter | AttributeTargets.ReturnValue, AllowMultiple = true, Inherited = false)]
[Conditional("DEBUG")]
internal sealed partial class NativeAnnotationAttribute : Attribute
{
    private readonly string _annotation;

    /// <summary>Initializes a new instance of the <see cref="NativeAnnotationAttribute" /> class.</summary>
    /// <param name="annotation">The annotation that was used in the native declaration.</param>
    public NativeAnnotationAttribute(string annotation)
    {
        _annotation = annotation;
    }

    /// <summary>Gets the annotation that was used in the native declaration.</summary>
    public string Annotation => _annotation;
}
