using System;

namespace OctEngine_Ascan.Models
{
    public class BscanDataEventArgs : EventArgs
    {
        public int FrameIndex { get; }
        public int TotalFrames { get; }
        public int Width { get; }
        public int Depth { get; }
        public byte[] BscanBuffer { get; }

        public BscanDataEventArgs(int frameIndex, int totalFrames, int width, int depth, byte[] bscanBuffer)
        {
            FrameIndex = frameIndex;
            TotalFrames = totalFrames;
            Width = width;
            Depth = depth;
            BscanBuffer = bscanBuffer;
        }
    }
}