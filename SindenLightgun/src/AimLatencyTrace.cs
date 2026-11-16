using System;
using System.Drawing;
using System.Globalization;
using System.IO;

namespace SindenLightgun
{
    // Opt-in diagnostic only. The input thread records fixed-size
    // numeric rows in RAM; formatting and disk I/O happen after it has stopped.
    internal sealed class AimLatencyTrace : IDisposable
    {
        private struct Row
        {
            internal long Generation,Received,Processed,Published,Reading;
            internal bool Tracked;
            internal PointF Raw,Filtered,RawGame,Sent;
        }
        private readonly Row[] rows=new Row[8192];
        private readonly string path;
        private int next,count;
        private long generation=-1;
        internal AimLatencyTrace(string path){this.path=path;}
        internal static AimLatencyTrace Create()
        {
            string path=Environment.GetEnvironmentVariable("LIGHTGUNBRIDGE_LATENCY_TRACE_PATH");
            return string.IsNullOrWhiteSpace(path)?null:new AimLatencyTrace(path);
        }
        internal void Record(CameraSnapshot frame,AimReading reading,GameDisplay display,PointF sent,bool tracked,long published)
        {
            if(frame==null || frame.Generation<=generation)return;
            generation=frame.Generation;
            var missing=new PointF(float.NaN,float.NaN);
            PointF raw=reading!=null && reading.Ticks==frame.ReceivedTicks?reading.RawPosition:missing;
            PointF rawGame=missing;
            if(display!=null && !float.IsNaN(raw.X))display.Map(raw,out rawGame);
            rows[next]=new Row{Generation=frame.Generation,Received=frame.ReceivedTicks,Processed=frame.ProcessedTicks,
                Published=published,Reading=reading?.Ticks??0,Tracked=tracked,Raw=raw,
                Filtered=reading?.Position??missing,RawGame=rawGame,Sent=sent};
            next=(next+1)%rows.Length;count=Math.Min(count+1,rows.Length);
        }
        public void Dispose()
        {
            if(count==0)return;
            try
            {
                Directory.CreateDirectory(Path.GetDirectoryName(Path.GetFullPath(path)));
                using(var writer=new StreamWriter(path,false))
                {
                    writer.WriteLine("generation,received_ticks,processed_ticks,published_ticks,reading_ticks,tracked,raw_x,raw_y,filtered_x,filtered_y,raw_game_x,raw_game_y,sent_x,sent_y");
                    for(int i=0;i<count;i++)
                    {
                        Row row=rows[(next-count+i+rows.Length)%rows.Length];
                        writer.WriteLine(string.Join(",",new[]{row.Generation.ToString(CultureInfo.InvariantCulture),
                            row.Received.ToString(CultureInfo.InvariantCulture),row.Processed.ToString(CultureInfo.InvariantCulture),
                            row.Published.ToString(CultureInfo.InvariantCulture),row.Reading.ToString(CultureInfo.InvariantCulture),row.Tracked?"1":"0",
                            F(row.Raw.X),F(row.Raw.Y),F(row.Filtered.X),F(row.Filtered.Y),F(row.RawGame.X),F(row.RawGame.Y),F(row.Sent.X),F(row.Sent.Y)}));
                    }
                }
            }
            catch(IOException error){LocalDiagnostics.Write("aim-latency",error.Message);}
            catch(UnauthorizedAccessException error){LocalDiagnostics.Write("aim-latency",error.Message);}
            count=0;
        }
        private static string F(float value)=>value.ToString("R",CultureInfo.InvariantCulture);
    }
}
