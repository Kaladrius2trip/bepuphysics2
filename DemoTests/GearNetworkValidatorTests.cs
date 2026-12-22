using Demos;
using Xunit;

namespace DemoTests;

public class GearNetworkValidatorTests
{
    [Fact]
    public void ConsistentChain_NoWarnings()
    {
        var v = new GearNetworkValidator();
        Assert.True(v.AddGear(1, 2, 2f));   // w2 = 2 w1
        Assert.True(v.AddGear(2, 3, 3f));   // w3 = 3 w2
        Assert.Empty(v.Warnings);
    }

    [Fact]
    public void ConsistentLoop_Accepted()
    {
        var v = new GearNetworkValidator();
        Assert.True(v.AddGear(1, 2, 2f));   // w2 = 2 w1
        Assert.True(v.AddGear(2, 3, 3f));   // w3 = 6 w1
        Assert.True(v.AddGear(1, 3, 6f));   // closes loop consistently (6 == 2*3)
        Assert.Empty(v.Warnings);
    }

    [Fact]
    public void InconsistentLoop_Rejected()
    {
        var v = new GearNetworkValidator();
        Assert.True(v.AddGear(1, 2, 2f));   // w2 = 2 w1
        Assert.True(v.AddGear(2, 3, 3f));   // w3 = 6 w1
        Assert.False(v.AddGear(1, 3, 5f));  // implied 6, requested 5 -> inconsistent
        Assert.Single(v.Warnings);
    }

    [Fact]
    public void DegenerateRatio_Rejected()
    {
        var v = new GearNetworkValidator();
        Assert.False(v.AddGear(1, 2, 0f));
        Assert.Single(v.Warnings);
    }
}
