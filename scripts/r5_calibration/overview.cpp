// One Orbbec 0614 depth stream. No RGB device, robot SDK, or motor access.
#include <OpenNI.h>
#include <chrono>
#include <ext/stdio_filebuf.h>
#include <unistd.h>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
using namespace openni;

static void require(bool ok, const char *what) {
    if (!ok) throw std::runtime_error(std::string(what)+": "+OpenNI::getExtendedError());
}

template<size_t N> static void array(std::ostream &out, const float (&values)[N]) {
    out << "[";
    for(size_t i=0;i<N;i++) out << (i ? "," : "") << values[i];
    out << "]";
}

static void capture(int count, std::ostream &out) {
    Array<DeviceInfo> devices;
    OpenNI::enumerateDevices(&devices);
    const DeviceInfo *target=nullptr;
    for(int i=0;i<devices.getSize();i++) {
        if(devices[i].getUsbVendorId()==0x2bc5 && devices[i].getUsbProductId()==0x0614) {
            require(!target,"ambiguous overview sensor");
            target=&devices[i];
        }
    }
    require(target,"Orbbec 2bc5:0614 is not accessible");
    Device d;
    require(d.open(target->getUri())==STATUS_OK,"depth open");
    char serial[256]={};
    int n=sizeof(serial);
    require(d.getProperty(DEVICE_PROPERTY_SERIAL_NUMBER,serial,&n)==STATUS_OK,"serial");
    OBCameraParams par{};
    require(d.getProperty(openni::OBEXTENSION_ID_CAM_PARAMS,&par)==STATUS_OK,"factory params");
    auto sensor=d.getSensorInfo(SENSOR_DEPTH);
    require(sensor,"no depth sensor");
    auto& modes=sensor->getSupportedVideoModes();
    const VideoMode *mode=nullptr;
    for(int i=0;i<modes.getSize();i++) {
        auto& m=modes[i];
        if(!count) std::cerr << m.getResolutionX()<<"x"<<m.getResolutionY()<<"@"<<m.getFps()<<" format "<<m.getPixelFormat()<<"\n";
        if(m.getPixelFormat()==PIXEL_FORMAT_DEPTH_1_MM && m.getResolutionX()==640 && m.getResolutionY()==400
           && (!mode || m.getFps()<mode->getFps())) mode=&m;
    }
    out << std::setprecision(10)<<"{\"serial\":\""<<serial<<"\",\"uri\":\""<<target->getUri()<<"\",\"depth\":";
    array(out,par.l_intr_p); out<<",\"color\":"; array(out,par.r_intr_p);
    out<<",\"R\":"; array(out,par.r2l_r); out<<",\"t_mm\":"; array(out,par.r2l_t);
    out<<",\"depth_D\":"; array(out,par.l_k); out<<",\"color_D\":"; array(out,par.r_k);
    out<<",\"width\":640,\"height\":400,\"unit_mm\":1,\"fps\":"<<(mode?mode->getFps():0)<<"}"<<std::endl;
    if(count==0) return;
    require(mode,"no 640x400 mm depth mode");
    VideoStream stream;
    require(stream.create(d,SENSOR_DEPTH)==STATUS_OK,"create");
    require(stream.setVideoMode(*mode)==STATUS_OK,"mode");
    require(stream.setMirroringEnabled(false)==STATUS_OK,"disable mirroring");
    require(d.getImageRegistrationMode()==IMAGE_REGISTRATION_OFF,"unexpected pre-registration");
    require(stream.start()==STATUS_OK,"start");
    uint64_t previous=0, last_index=0;
    for(int i=-6;i<count;i++){
        VideoStream *streams[]={&stream};
        int idx=-1;
        require(OpenNI::waitForAnyStream(streams,1,&idx,3000)==STATUS_OK,"timeout");
        VideoFrameRef f;
        require(stream.readFrame(&f)==STATUS_OK && f.isValid(),"read frame");
        auto now=std::chrono::steady_clock::now().time_since_epoch();
        require(f.getWidth()==640 && f.getHeight()==400 && f.getStrideInBytes()>=1280 &&
                f.getVideoMode().getPixelFormat()==PIXEL_FORMAT_DEPTH_1_MM &&
                !stream.getMirroringEnabled() && !f.getCroppingEnabled(),"format changed");
        if(i<0) continue;
        uint64_t header[]={f.getTimestamp(),static_cast<uint64_t>(f.getFrameIndex()),
            static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(now).count())};
        if (header[0]<=previous) std::cerr<<"invalid device time "<<previous<<" -> "<<header[0]<<" at "<<header[1]<<"\n";
        require(header[1]>last_index && header[0]>previous,"stale frame");
        last_index=header[1];
        previous=header[0];
        out.write(reinterpret_cast<char*>(header),sizeof(header));
        for(int y=0;y<400;y++) out.write(static_cast<const char*>(f.getData())+y*f.getStrideInBytes(),1280);
        out.flush();
        require(out.good(),"closed output");
    }
    stream.stop();
}
int main(int argc,char** argv) {
    if(argc!=2) return 2;
    // The vendor library writes diagnostics to stdout even with logging off.
    __gnu_cxx::stdio_filebuf<char> buffer(dup(STDOUT_FILENO), std::ios::out);
    if (!buffer.is_open() || dup2(STDERR_FILENO, STDOUT_FILENO)<0) return 2;
    std::ostream out(&buffer);
    int count=std::stoi(argv[1]);
    if(count<0 || count>60 || OpenNI::initialize()!=STATUS_OK) return 2;
    int status=0;
    try { capture(count, out); }
    catch(const std::exception &e) { std::cerr<<e.what()<<"\n"; status=1; }
    OpenNI::shutdown();
    return status;
}
