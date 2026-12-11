using System.Runtime.CompilerServices;

// Everything crossing the native boundary is blittable (pointers, ints,
// floats, UTF-8 bytes), so the runtime needs no marshalling stubs.
[assembly: DisableRuntimeMarshalling]
[assembly: InternalsVisibleTo("EspLego.WebUi.Tests")]
