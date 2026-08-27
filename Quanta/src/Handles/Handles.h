struct QUANTA_API RigidbodyHandle
{
    /// <summary>
    /// Index in the handle to memory map.
    /// </summary>
    private int value;

    /// <summary>
    /// Initializes a new instance of the <see cref="RigidbodyHandle"/> struct.
    /// </summary>
    /// <param name="value">The body id.</param>
    public RigidbodyHandle(int value)
    {
        this.value = value;
    }

    bool operator==(const RigidbodyHandle& other) const
    {
        return index == other.index && generation == other.generation;
    }

    bool operator!=(const RigidbodyHandle& other) const
    {
        return !(*this == other);
    }
}

struct QUANTA_API SoftbodyHandle
{
    /// <summary>
    /// Index in the handle to memory map.
    /// </summary>
    private int value;

    /// <summary>
    /// Initializes a new instance of the <see cref="SoftbodyHandle"/> struct.
    /// </summary>
    /// <param name="value">The body id.</param>
    public SoftbodyHandle(int value)
    {
        this.value = value;
    }

    bool operator==(const SoftbodyHandle& other) const
    {
        return index == other.index && generation == other.generation;
    }

    bool operator!=(const SoftbodyHandle& other) const
    {
        return !(*this == other);
    }
}

struct QUANTA_API StaticHandle
{
    /// <summary>
    /// Index in the handle to memory map.
    /// </summary>
    private int value;

    /// <summary>
    /// Initializes a new instance of the <see cref="StaticHandle"/> struct.
    /// </summary>
    /// <param name="value">The static id.</param>
    public StaticHandle(int value)
    {
        this.value = value;
    }

    bool operator==(const StaticHandle& other) const
    {
        return index == other.index && generation == other.generation;
    }

    bool operator!=(const StaticHandle& other) const
    {
        return !(*this == other);
    }
}