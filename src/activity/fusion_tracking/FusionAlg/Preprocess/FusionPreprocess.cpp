#include "FusionPreprocess.h"


// namespace fs = std::experimental::filesystem;

CFusionPreprocess::CFusionPreprocess()
{
    LOG(INFO) << "Fusion data preprocessing status :   start.";
}

CFusionPreprocess::~CFusionPreprocess()
{

}

void CFusionPreprocess::init(CSelfAlgParam* p_pAlgParam)
{
    LOG(INFO) << "CFusionPreprocess::init status :   start";

    // 1. 预处理参数获取
    p_PreFuTrAlgParam = *(static_cast<CSelfAlgParam *>(p_pAlgParam));

    // 2.加载配置文件路径
    cam_num_ = p_PreFuTrAlgParam.m_tCameraParam.unCameraCount();
    m_CameraParam = p_PreFuTrAlgParam.m_tCameraParam;
    img_Width = p_PreFuTrAlgParam.m_fusion_parameter["fusion_param"]["camera_raw_size"][0];
    img_High = p_PreFuTrAlgParam.m_fusion_parameter["fusion_param"]["camera_raw_size"][1];
    projectmatch_iou_thresh = p_PreFuTrAlgParam.m_fusion_parameter["fusion_param"]["projectmatch_iou_thresh"];

    LOG(INFO) << "CFusionPreprocess::init status :   finish!";
}

void CFusionPreprocess::execute()
{
    auto t_start = std::chrono::high_resolution_clock::now();
    LOG(INFO) << "CFusionPreprocess::execute  status :  started.";

    // 1. 融合预处理数据获取
    CAlgResult p_pSrcData = static_cast<CAlgResult>(getCommonData()->FuTrAlgdata);
    // 核验融合数据的合法性
    if (p_pSrcData.vecFrameResult().size() < 1)   
    {
        LOG(ERROR) << " CFusionPreprocess::execute Error : Fusion data is empty.";
    }

    // 2. 预处理输出数据初始化
    xt::xarray<float> pcResult;
    std::vector<xt::xarray<float>> vecPctoVideoResult;
    std::vector<xt::xarray<float>> m_vecVideoResult;

    // 3. 遍历所有帧数据，构建点云结果数据和图像结果数据
    int _camera_num = 0;
    for (int i=0; i< p_pSrcData.vecFrameResult().size(); i++)
    {
        LOG(INFO) << " p_pSrcData.vecFrameResult()[i].eDataType() : " << (int)p_pSrcData.vecFrameResult()[i].eDataType();

        // 3.1 融合原始数据保存
        if(p_PreFuTrAlgParam.m_fusion_parameter["fusion_param"]["save_raw_data"])
        {
            std::string l_sOutPutPath = p_PreFuTrAlgParam.m_strRootPath + "/SaveData/";
            save_input_to_npy(l_sOutPutPath,  p_pSrcData);
        }

        // 3.2 点云数据转换
        if (p_pSrcData.vecFrameResult()[i].eDataType() == DATA_TYPE_PC_RESULT)       //3=点云类型
        {
            PcAlgResTransfer(&p_pSrcData.vecFrameResult()[i], pcResult);
        }
        // 3.3 图像数据转换
        else if (p_pSrcData.vecFrameResult()[i].eDataType() == DATA_TYPE_VIDEO_RESULT)  // 6=视频类型
        {
            _camera_num ++;
            xt::xarray<float> video;

            // 3.3.1 图像数据转换
            video = VideoAlgResTransfer(&p_pSrcData.vecFrameResult()[i], _camera_num);
            // LOG(INFO) << "0.camera_" << _camera_num << "VideoAlgResTransfer : " <<video.shape()[0];
            // 3.3.2 根据相机反映射配置，对相机检测目标进行过滤
            // auto col = xt::view(video, xt::all(), 10);
            // col = xt::where(col >= 1.0, 0.98, col);
            // LOG(INFO) << "col: " << col;
            // auto filter_box_x_index = xt::where(xt::col(video, 0) < 0.001f && xt::col(video, 0) >= 0.0f)[0];

            // LOG(INFO) << "Filter indices: " << filter_box_x_index;

            // video = xt::view(video, xt::drop(filter_box_x_index));
            // LOG(INFO) << "1.camera_" << _camera_num << "VideoAlgResTransfer : " <<video.shape()[0];
            m_vecVideoResult.push_back(video);
        }
    }

    // 4. （多相机目标与对应点云目标进行Iou匹配）点云投影至相机坐标系下的目标和对应相机目标
    // LOG(INFO) << "Videodetection Result.size()： "<< m_vecVideoResult.size() ;
    if(pcResult.shape()[0] > 0)
    {
        for(size_t i  = 0; i < cam_num_; i++)
        {
            vecPctoVideoResult.push_back(PcToVideoTransform(pcResult, m_vecVideoResult, i));
        }
    }
    // 4. 融合跟踪预处理数据输出
    m_CommonData->m_vecVideoXarrayResult = m_vecVideoResult;
    m_CommonData->m_fPcXarrayResult = pcResult;

    setCommonData(m_CommonData);
    LOG(INFO) << "CFusionPreprocess::execute  status :  finish!";

    auto t_end = std::chrono::high_resolution_clock::now();
    auto latency_all = (std::chrono::duration_cast<std::chrono::duration<int, std::micro>>(t_end - t_start).count())/1000;
}

void CFusionPreprocess::PcAlgResTransfer(CFrameResult *p_pPcResult, xt::xarray<float>& PcResult)
{
    // x,y,w,l,theta(角度),z,h,label,speed, id, score, [x_min,y_min,x_max,y_max,] data_source, [data_channel]
    PcResult = xt::zeros<float>({int(p_pPcResult->vecObjectResult().size()), 17});
    LOG(INFO) << "PcAlgResTransfer Lidar Nums: " << p_pPcResult->vecObjectResult().size();
    for (int i = 0; i < int(p_pPcResult->vecObjectResult().size()); i++)
    {   
        PcResult(i, 0) = float(p_pPcResult->vecObjectResult()[i].sXCoord()) / 100;         // x
        PcResult(i, 1) = float(p_pPcResult->vecObjectResult()[i].sYCoord()) / 100;         // y
        PcResult(i, 2) = float(p_pPcResult->vecObjectResult()[i].usWidth()) / 100;         // w
        PcResult(i, 3) = float(p_pPcResult->vecObjectResult()[i].usLength()) / 100;        // l
        PcResult(i, 4) = float(p_pPcResult->vecObjectResult()[i].sCourseAngle()); //* 180 / PI; // theta
        PcResult(i, 5) = float(p_pPcResult->vecObjectResult()[i].sZCoord()) / 100;         // z
        PcResult(i, 6) = float(p_pPcResult->vecObjectResult()[i].usHeight()) / 100;        // h
        PcResult(i, 7) = PcClass2label(p_pPcResult->vecObjectResult()[i].strClass(), p_PreFuTrAlgParam.m_fusion_parameter);  // label
        PcResult(i, 8) = float(p_pPcResult->vecObjectResult()[i].sSpeed());             // speed
        PcResult(i, 9) = p_pPcResult->vecObjectResult()[i].usTargetId();                 // id
        PcResult(i, 10) = float(p_pPcResult->vecObjectResult()[i].fPcConfidence()) / 100; // score  
        PcResult(i, 11) = float(-1000);     // x_min
        PcResult(i, 12) = float(-1000);     // y_min
        PcResult(i, 13) = float(-1000);     // x_max
        PcResult(i, 14) = float(-1000);     // y_max
        PcResult(i, 15) = float(2);// 2;     // data_source ..ucSource;       // CAlgResult.idl在融合结果中使用，每个目标的来源，0无数据，1相机，2激光雷达，3毫米波，4相机和雷达融合
        PcResult(i, 16) = 0;     // data_channel
    }
}

xt::xarray<float> CFusionPreprocess::VideoAlgResTransfer(CFrameResult *p_pVideoResult, int channel)
{

    xt::xarray<float> each_video_for_fusion_box;
    int each_video_box_num = p_pVideoResult->vecObjectResult().size();
    LOG(INFO) << "each_video_box_num :" << each_video_box_num ;
    if (each_video_box_num == 0)        // 该路相机的目标框集个数为0
    {
        each_video_for_fusion_box = xt::empty<float>({0, 17});
    }
    else
    {
        each_video_for_fusion_box = xt::zeros<float>({each_video_box_num, 17});
        // 遍历一路相机的所有目标框
        for (int j = 0; j < each_video_box_num; j++)
        {                                                                                                                                                // 遍历某一路相机的所有目标框
            each_video_for_fusion_box(j, 0) = float(p_pVideoResult->vecObjectResult()[j].sXCoord()) / 100;                                                        // x
            each_video_for_fusion_box(j, 1) = float(p_pVideoResult->vecObjectResult()[j].sYCoord()) / 100;                                                        // y
            each_video_for_fusion_box(j, 2) = float(p_pVideoResult->vecObjectResult()[j].usWidth()) / 100;                                                        // w
            each_video_for_fusion_box(j, 3) = float(p_pVideoResult->vecObjectResult()[j].usLength()) / 100;                                                       // l
            each_video_for_fusion_box(j, 4) = float(p_pVideoResult->vecObjectResult()[j].sCourseAngle()) / 100;                                                         // theta
            each_video_for_fusion_box(j, 5) = float(p_pVideoResult->vecObjectResult()[j].sZCoord()) / 100;                                                        // z
            each_video_for_fusion_box(j, 6) = float(p_pVideoResult->vecObjectResult()[j].usHeight()) / 100;                                                       // h
            each_video_for_fusion_box(j, 7) = VideoClass2label(p_pVideoResult->vecObjectResult()[j].strClass(), p_PreFuTrAlgParam.m_fusion_parameter); // label
            each_video_for_fusion_box(j, 8) = float(p_pVideoResult->vecObjectResult()[j].sSpeed()) / 100;
            each_video_for_fusion_box(j, 9) = p_pVideoResult->vecObjectResult()[j].usTargetId();
            each_video_for_fusion_box(j, 10) = float(p_pVideoResult->vecObjectResult()[j].fVideoConfidence()) / 100;      // 0~1之间
            each_video_for_fusion_box(j, 11) = p_pVideoResult->vecObjectResult()[j].fTopLeftX();    
            each_video_for_fusion_box(j, 12) = p_pVideoResult->vecObjectResult()[j].fTopLeftY();
            each_video_for_fusion_box(j, 13) = p_pVideoResult->vecObjectResult()[j].fBottomRightX();
            each_video_for_fusion_box(j, 14) = p_pVideoResult->vecObjectResult()[j].fBottomRightY();
            each_video_for_fusion_box(j, 15) = p_pVideoResult->vecObjectResult()[j].ucSource();
            each_video_for_fusion_box(j, 16) = float(channel);
            // 打印目标的标签和置信度
            // LOG(INFO) << "Target ID: " << p_pVideoResult->vecObjectResult()[j].usTargetId()
            //         << ", Label: " << p_pVideoResult->vecObjectResult()[j].strClass()
            //         << ", Confidence: " << each_video_for_fusion_box(j, 10);
        }
    }
    return each_video_for_fusion_box;
}

int CFusionPreprocess::PcClass2label(std::string &p_strClass, nlohmann::json fusion_parameter)
{
    for (int i = 0; i < fusion_parameter["fusion_param"]["m_strPcClass"].size(); i++)
    {
        if (p_strClass == fusion_parameter["fusion_param"]["m_strPcClass"][i])
        {
            return fusion_parameter["fusion_param"]["lidar_class_to_fusion_class"][std::to_string(i)];
        }
    }
    return 0;
}

int CFusionPreprocess::VideoClass2label( std::string &p_strClass, nlohmann::json fusion_parameter)
{
    for (int i = 0; i < fusion_parameter["fusion_param"]["m_strVideoClass"].size(); i++)
    {
        if (p_strClass == fusion_parameter["fusion_param"]["m_strVideoClass"][i])
        {
            return fusion_parameter["fusion_param"]["video_class_to_fusion_class"][std::to_string(i)];
        }
    }
    return 0;
}

void CFusionPreprocess::save_input_to_npy(std::string path, CAlgResult outputAlgResult){

    std::string frameName;
    int pc_flag = 0;
    string frameID;
    string PcFrameID;
    string VideoFrameID;
    for(int i = 0 ; i < outputAlgResult.vecFrameResult().size(); i++)
    {
        if (outputAlgResult.vecFrameResult()[i].eDataType() == DATA_TYPE_PC_RESULT)
        {
            pc_flag = 1;
            PcFrameID = std::to_string(outputAlgResult.vecFrameResult()[i].unFrameId());
        }else if (outputAlgResult.vecFrameResult()[i].eDataType() == DATA_TYPE_VIDEO_RESULT)
        {
            VideoFrameID = std::to_string(outputAlgResult.vecFrameResult()[i].unFrameId());
        }
    }
    frameID = VideoFrameID;
    if(pc_flag){
        frameID = PcFrameID;
    }
    for(int i = 0 ; i < outputAlgResult.vecFrameResult().size(); i++)
    {
        char frameNum[7];
        if (outputAlgResult.vecFrameResult()[i].eDataType() == DATA_TYPE_PC_RESULT)
        {
            snprintf(frameNum, sizeof(frameNum), "%06d", outputAlgResult.vecFrameResult()[0].unFrameId());
            frameName = std::string(path + "PcResults/Frame_" + frameID + ".npy");

        }
        else if (outputAlgResult.vecFrameResult()[i].eDataType() == DATA_TYPE_VIDEO_RESULT)
        {
            snprintf(frameNum, sizeof(frameNum), "%06d", outputAlgResult.vecFrameResult()[0].unFrameId());
            int cnum = outputAlgResult.vecFrameResult()[i].tCameraSupplement().ucCameraId();
            frameName = std::string(path + "VL_"+ std::to_string(cnum) + "/Frame_" + frameID + ".npy");
        }

        int size_out = outputAlgResult.vecFrameResult()[i].vecObjectResult().size();
        xt::xarray<float> all_boxes = xt::zeros<float>({size_out, 12});
        for (int j = 0; j < outputAlgResult.vecFrameResult()[i].vecObjectResult().size(); j++)
        {
            all_boxes(j, 0) = outputAlgResult.vecFrameResult()[i].vecObjectResult()[j].sXCoord()/100.0;
            all_boxes(j, 1) = outputAlgResult.vecFrameResult()[i].vecObjectResult()[j].sYCoord()/100.0;
            all_boxes(j, 2) = outputAlgResult.vecFrameResult()[i].vecObjectResult()[j].sZCoord()/100.0;
            all_boxes(j, 3) = outputAlgResult.vecFrameResult()[i].vecObjectResult()[j].usWidth()/100.0;
            all_boxes(j, 4) = outputAlgResult.vecFrameResult()[i].vecObjectResult()[j].usLength()/100.0;
            all_boxes(j, 5) = outputAlgResult.vecFrameResult()[i].vecObjectResult()[j].usHeight()/100.0;
            all_boxes(j, 6) = outputAlgResult.vecFrameResult()[i].vecObjectResult()[j].sSpeed()/100.0;
            all_boxes(j, 7) = outputAlgResult.vecFrameResult()[i].vecObjectResult()[j].sCourseAngle();
            std::string cls1 = outputAlgResult.vecFrameResult()[i].vecObjectResult()[j].strClass() ;
            all_boxes(j, 8) = VideoClass2label(cls1, p_PreFuTrAlgParam.m_fusion_parameter);
            all_boxes(j, 9) = outputAlgResult.vecFrameResult()[i].vecObjectResult()[j].ucSource();
            all_boxes(j, 10) = outputAlgResult.vecFrameResult()[i].vecObjectResult()[j].fPcConfidence();
            all_boxes(j, 11) = outputAlgResult.vecFrameResult()[i].vecObjectResult()[j].usTargetId();
        }

        std::experimental::filesystem::path pathObj = (frameName);
        if(!std::experimental::filesystem::exists(pathObj.parent_path()))
        {
            std::experimental::filesystem::create_directories(pathObj.parent_path());
        }
        xt::dump_npy(frameName, all_boxes);
    }
}


// 新增函数：将雷达目标转换为图像上的二维目标框
// xt::xarray<float> CFusionPreprocess::PcToVideoTransform(xt::xarray<float>& pc, std::vector<xt::xarray<float>> vecVideoResult, size_t index_cam)
// {   
//     size_t num_boxes = pc.shape()[0];
//     // image_boxes = xt::zeros<float>({num_boxes, 4}); // 每个目标框包含4个值：x_min, y_min, x_max, y_max
//     // LOG(INFO) << "PcToVideoTransform pcResult.size():" << num_boxes << "videoResult[0].size(): " << vecVideoResult[0].shape()[0];
//     // 获取相机内参矩阵K
//     xt::xarray<float> K = xt::adapt(m_CameraParam.vecCameraDev()[index_cam].vecInParameter(), {3, 3});

//     // 获取相机旋转矩阵R
//     xt::xarray<float> R = xt::adapt(m_CameraParam.vecCameraDev()[index_cam].vecRotateMatrix(), {3, 3});

//     // 获取相机平移向量T
//     xt::xarray<float> T = xt::adapt(m_CameraParam.vecCameraDev()[index_cam].vecTranslationMatrix(), {3, 1});

//     // 获取畸变系数
//     std::vector<float> dist_coeffs = m_CameraParam.vecCameraDev()[index_cam].vecDistMatrix();

//     // 构建外参矩阵RT
//     xt::xarray<float> RT = xt::hstack(xt::xtuple(R, T));

//     // // 打印内参矩阵K
//     // std::cout << "Camera " << index_cam << " - Intrinsic Matrix K:" << std::endl;
//     // std::cout << K << std::endl;

//     // // 打印旋转矩阵R
//     // std::cout << "Camera " << index_cam << " - Rotation Matrix R:" << std::endl;
//     // std::cout << R << std::endl;

//     // // 打印平移向量T
//     // std::cout << "Camera " << index_cam << " - Translation Vector T:" << std::endl;
//     // std::cout << T << std::endl;

//     // // 打印畸变系数
//     // std::cout << "Camera " << index_cam << " - Distortion Coefficients:" << std::endl;
//     // for (size_t i = 0; i < dist_coeffs.size(); ++i) {
//     //     std::cout << "dist_coeffs[" << i << "]: " << dist_coeffs[i] << std::endl;
//     // }

//     // // 打印外参矩阵RT
//     // std::cout << "Camera " << index_cam << " - Extrinsic Matrix RT:" << std::endl;
//     // std::cout << RT << std::endl;

//     for (size_t i = 0; i < num_boxes; ++i)
//     {
//         // 获取目标框的中心坐标和尺寸
//         float x = pc(i, 0);
//         float y = pc(i, 1);
//         float z = pc(i, 5);
//         float w = pc(i, 2);
//         float h = pc(i, 6);
//         float l = pc(i, 3);

//         // LOG(INFO) << "Original 3D Box: x y z w h l : " 
//         //         << x << " " << y << " " << z 
//         //         << " " << w << " " << h << " " << l;

//         // 计算目标框的八个顶点
//         std::vector<xt::xarray<float>> corners = {
//             {x - w / 2, y - l / 2, z - h / 2, 1.0},
//             {x + w / 2, y - l / 2, z - h / 2, 1.0},
//             {x - w / 2, y + l / 2, z - h / 2, 1.0},
//             {x + w / 2, y + l / 2, z - h / 2, 1.0},
//             {x - w / 2, y - l / 2, z + h / 2, 1.0},
//             {x + w / 2, y - l / 2, z + h / 2, 1.0},
//             {x - w / 2, y + l / 2, z + h / 2, 1.0},
//             {x + w / 2, y + l / 2, z + h / 2, 1.0}
//         };

//         float x_min = std::numeric_limits<float>::max();
//         float y_min = std::numeric_limits<float>::max();
//         float x_max = std::numeric_limits<float>::lowest();
//         float y_max = std::numeric_limits<float>::lowest();

//         bool valid_projection = true;
//         for (const auto& corner : corners)
//         {
//             try {
//                 // 使用相机外参将三维坐标转换到相机坐标系
//                 xt::xarray<float> camera_coord = xt::linalg::dot(RT, corner);
                
//                 // 打印 camera_coord
//                 // LOG(INFO) << "Camera coordinates: " << camera_coord;

//                 // 检查相机坐标系下的深度
//                 if (camera_coord(2) <= 0) {
//                     LOG(WARNING) << "Point behind camera plane: z = " << camera_coord(2);
//                     valid_projection = false;
//                     break;
//                 }

//                 // 使用相机内参将三维坐标转换为二维图像坐标
//                 xt::xarray<float> point_2d = xt::linalg::dot(K, camera_coord);
//                 // 打印 camera_coord
//                 // LOG(INFO) << "point_2d: " << point_2d;

//                 // 安全的归一化
//                 float w = point_2d(2);
//                 if (std::abs(w) < 1e-10) {
//                     LOG(WARNING) << "Near-zero depth value";
//                     valid_projection = false;
//                     break;
//                 }

//                 float u = point_2d(0) / w;
//                 float v = point_2d(1) / w;
//                 // LOG(INFO) << "u: " << u << "v : " << v ;

//                 // // 畸变校正
//                 // float r2 = u * u + v * v;
//                 // float r4 = r2 * r2;
//                 // float r6 = r4 * r2;

//                 // float k1 = dist_coeffs[0];
//                 // float k2 = dist_coeffs[1];
//                 // float p1 = dist_coeffs[2];
//                 // float p2 = dist_coeffs[3];
//                 // float k3 = dist_coeffs[4];

//                 // // 更稳定的畸变校正
//                 // float x_distorted = u * (1 + k1 * r2 + k2 * r4 + k3 * r6) 
//                 //                     + 2 * p1 * u * v 
//                 //                     + p2 * (r2 + 2 * u * u);
//                 // float y_distorted = v * (1 + k1 * r2 + k2 * r4 + k3 * r6) 
//                 //                     + p1 * (r2 + 2 * v * v) 
//                 //                     + 2 * p2 * u * v;

//                 // LOG(INFO) << "x_distorted: " << x_distorted << "y_distorted : " << y_distorted ;
//                 // 获取矫正后的坐标
//                 float x_distorted = u;
//                 float y_distorted = v;
//                 // LOG(INFO) << "x_distorted: " << x_distorted << "y_distorted : " << y_distorted ;

//                 // 检查数值有效性
//                 if (std::isnan(x_distorted) || std::isnan(y_distorted) || 
//                     std::isinf(x_distorted) || std::isinf(y_distorted)) {
//                     LOG(WARNING) << "Invalid distorted coordinates";
//                     valid_projection = false;
//                     break;
//                 }
//                 // // 添加对 x_distorted 和 y_distorted 的范围检查
//                 // if (x_distorted < -1e6 || x_distorted > 1e6 || 
//                 //     y_distorted < -1e6 || y_distorted > 1e6) {
//                 //     LOG(WARNING) << "Distorted coordinates out of reasonable bounds: "
//                 //                 << x_distorted << ", " << y_distorted;
//                 //     valid_projection = false;
//                 //     break;
//                 // }

//                 // 更新目标框的最小和最大值
//                 x_min = std::min(x_min, x_distorted);
//                 y_min = std::min(y_min, y_distorted);
//                 x_max = std::max(x_max, x_distorted);
//                 y_max = std::max(y_max, y_distorted);

//             } catch (const std::exception& e) {
//                 LOG(ERROR) << "Projection error: " << e.what();
//                 valid_projection = false;
//                 break;
//             }
//         }

//         // 如果投影无效，跳过此目标
//         if (!valid_projection) {
//             LOG(WARNING) << "Invalid projection for 3D box";
//             continue;
//         }

//         // 判断目标框是否在图像范围内
//         if (x_max < 0 || x_min > img_Width || y_max < 0 || y_min > img_High)
//         {
//             LOG(INFO) << "Box outside image bounds: " 
//                     << x_min << " " << y_min << " " 
//                     << x_max << " " << y_max ;
//                     // << " Image width: " << img_Width 
//                     // << " Image height: " << img_High;
//             continue;
//         }

//         // 调整目标框的顶点值，使其在图像范围内
//         x_min = std::max(0.0f, x_min);
//         y_min = std::max(0.0f, y_min);
//         x_max = std::min(static_cast<float>(img_Width), x_max);
//         y_max = std::min(static_cast<float>(img_High), y_max);

//         // 将调整后的目标框顶点值赋值给点云数据
//         pc(i, 11) = x_min;
//         pc(i, 12) = y_min;
//         pc(i, 13) = x_max;
//         pc(i, 14) = y_max;

//         LOG(INFO) << "Projected box for camera " << std::to_string(index_cam) 
//                 << ": (" << x_min << ", " << y_min 
//                 << ") - (" << x_max << ", " << y_max << ")";
//     }

//     // // 匹配点云和相机目标，并进行目标信息融合
//     // // LOG(INFO) << 
//     // for(int i = 0; i < vecVideoResult.size(); i++)
//     // {   
        
//     //     // 将 xt::xarray 转换为 cv::Mat
//     //     cv::Mat K(3, 3, CV_32F, xt::adapt(m_CameraParam.vecCameraDev()[i].vecInParameter(), {3, 3}).data()); // K 矩阵
//     //     cv::Mat D(m_CameraParam.vecCameraDev()[i].vecDistMatrix()); // D 矩阵
//     //     D = cv::Mat(dist_coeffs).reshape(1, 1); // 将一维向量转换为 1 行 5 列的矩阵

//     //     // LOG(INFO) << "vecVideoResult_camera_" << i << " : " << vecVideoResult[i].shape()[0];
//     //     for(int j = 0; j < vecVideoResult[i].shape()[0]; j++)
//     //     {
//     //         // float x_min = vecVideoResult[i][j, 11];
//     //         // float y_min = vecVideoResult[i][j, 12];
//     //         // float x_max = vecVideoResult[i][j, 13];
//     //         // float y_max = vecVideoResult[i][j, 14];

//     //         std::vector<cv::Point2f> corners(4);
//     //         corners[0] = cv::Point2f(vecVideoResult[i][j, 11], vecVideoResult[i][j, 12]); // 左上角
//     //         corners[1] = cv::Point2f(vecVideoResult[i][j, 13], vecVideoResult[i][j, 12]); // 右上角
//     //         corners[2] = cv::Point2f(vecVideoResult[i][j, 13], vecVideoResult[i][j, 14]); // 右下角
//     //         corners[3] = cv::Point2f(vecVideoResult[i][j, 11], vecVideoResult[i][j, 14]); // 左下角
//     //         LOG(INFO) << "image detection object to before image_" << std::to_string(i) << "lefttop and rightbottom : " << vecVideoResult[i][j, 11] << " " << vecVideoResult[i][j, 12] << " " << vecVideoResult[i][j, 13] << " " << vecVideoResult[i][j, 14];
//     //         // 使用 OpenCV 进行去畸变
//     //         std::vector<cv::Point2f> undistorted_corners;
//     //         cv::undistortPoints(corners, undistorted_corners, K, D);

//     //         // 更新目标框的角点信息
//     //         float x_min = undistorted_corners[0].x; // 更新左上角
//     //         float y_min = undistorted_corners[0].y;
//     //         float x_max = undistorted_corners[1].x; // 更新右上角
//     //         float y_max = undistorted_corners[1].y;

//     //         // vecVideoResult[i][j, 11] = undistorted_corners[0].x; // 更新左上角
//     //         // vecVideoResult[i][j, 12] = undistorted_corners[0].y;
//     //         // vecVideoResult[i][j, 13] = undistorted_corners[1].x; // 更新右上角
//     //         // vecVideoResult[i][j, 14] = undistorted_corners[1].y;
//     //         LOG(INFO) << "image detection object to after image_" << std::to_string(i) << "lefttop and rightbottom : " << x_min << " " << y_min << " " << x_max << " " << y_max;
//     //     }
//     // }
//     MatchAndFuseTargets(pc, vecVideoResult, index_cam);
//     LOG(INFO) << "CFusionPreprocess::PcToVideoTransform ---- status : end!";
//     return pc;
// }


// 新增函数：将雷达目标转换为图像上的二维目标框
xt::xarray<float> CFusionPreprocess::PcToVideoTransform(xt::xarray<float>& pc, std::vector<xt::xarray<float>> vecVideoResult, size_t index_cam)
{   
    size_t num_boxes = pc.shape()[0];
    // LOG(INFO) << "Number of boxes: " << num_boxes;

    xt::xarray<float> K_float = xt::adapt(m_CameraParam.vecCameraDev()[index_cam].vecInParameter(), {3, 3});
    xt::xarray<double> K = xt::cast<double>(K_float); // 转换为 double
    cv::Mat K_mat = cv::Mat(3, 3, CV_64F, K.data()); // 转换为 cv::Mat

    // 获取相机旋转矩阵 R
    xt::xarray<float> R_float = xt::adapt(m_CameraParam.vecCameraDev()[index_cam].vecRotateMatrix(), {3, 3});
    xt::xarray<double> R = xt::cast<double>(R_float); // 转换为 double
    cv::Mat R_mat = cv::Mat(3, 3, CV_64F, R.data()); // 转换为 cv::Mat

    // 获取相机平移向量 T
    xt::xarray<float> T_float = xt::adapt(m_CameraParam.vecCameraDev()[index_cam].vecTranslationMatrix(), {3, 1});
    xt::xarray<double> T = xt::cast<double>(T_float); // 转换为 double
    cv::Mat T_mat = cv::Mat(3, 1, CV_64F, T.data()); // 转换为 cv::Mat

    // 获取畸变系数
    std::vector<float> dist_coeffs_float = m_CameraParam.vecCameraDev()[index_cam].vecDistMatrix();
    std::vector<double> dist_coeffs(dist_coeffs_float.begin(), dist_coeffs_float.end()); // 转换为 double
    cv::Mat dist_coeffs_double = cv::Mat(dist_coeffs).reshape(1, 1); // 转换为 cv::Mat，行向量


    // // 打印 K 的内容、类型和形状
    // std::cout << "Camera matrix K:\n" << K << std::endl;
    // // std::cout << "K size: " << K.size() << ", type: " << K.type() << std::endl;

    // // 打印 R 的内容、类型和形状
    // std::cout << "Rotation matrix R:\n" << R << std::endl;
    // // std::cout << "R size: " << R.size() << ", type: " << R.type() << std::endl;

    // // 打印 T 的内容、类型和形状
    // std::cout << "Translation vector T:\n" << T << std::endl;
    // // std::cout << "T size: " << T.size() << ", type: " << T.type() << std::endl;

    // // 打印 dist_coeffs_double 的内容、类型和形状
    // std::cout << "Distortion coefficients (double):\n" << dist_coeffs_double << std::endl;
    // std::cout << "dist_coeffs_double size: " << dist_coeffs_double.size() << ", type: " << dist_coeffs_double.type() << std::endl;


    // 创建一个矩阵来存储所有三维点
    cv::Mat all_corners(8 * num_boxes, 3, CV_64F); // 每个目标框有8个顶点

    for (size_t i = 0; i < num_boxes; ++i)
    {
        // 获取目标框的中心坐标和尺寸
        float x = pc(i, 0);
        float y = pc(i, 1);
        float z = pc(i, 5);
        float w = pc(i, 2);
        float h = pc(i, 6); 
        float l = pc(i, 3);

        // LOG(INFO) << "Original 3D Box: x y z w h l : " 
        //         << x << " " << y << " " << z 
        //         << " " << w << " " << h << " " << l;

        // 计算目标框的八个顶点
        std::vector<cv::Mat> corners = {
            (cv::Mat_<double>(1, 3) << x - w / 2, y - l / 2, z - h / 2),
            (cv::Mat_<double>(1, 3) << x + w / 2, y - l / 2, z - h / 2),
            (cv::Mat_<double>(1, 3) << x - w / 2, y + l / 2, z - h / 2),
            (cv::Mat_<double>(1, 3) << x + w / 2, y + l / 2, z - h / 2),
            (cv::Mat_<double>(1, 3) << x - w / 2, y - l / 2, z + h / 2),
            (cv::Mat_<double>(1, 3) << x + w / 2, y - l / 2, z + h / 2),
            (cv::Mat_<double>(1, 3) << x - w / 2, y + l / 2, z + h / 2),
            (cv::Mat_<double>(1, 3) << x + w / 2, y + l / 2, z + h / 2)
        };

        // 将当前目标框的八个顶点存储到 all_corners 矩阵中
        for (size_t j = 0; j < corners.size(); ++j) {
            all_corners.at<double>(i * 8 + j, 0) = corners[j].at<double>(0, 0);
            all_corners.at<double>(i * 8 + j, 1) = corners[j].at<double>(0, 1);
            all_corners.at<double>(i * 8 + j, 2) = corners[j].at<double>(0, 2);
        }
    }

    // 使用 cv::projectPoints 进行投影
    cv::Mat projected_points;
    cv::projectPoints(all_corners, R_mat, T_mat, K_mat, dist_coeffs_double, projected_points);

    // 更新目标框的最小和最大值
    for (size_t i = 0; i < num_boxes; ++i)
    {
        float x_min = std::numeric_limits<float>::max();
        float y_min = std::numeric_limits<float>::max();
        float x_max = std::numeric_limits<float>::lowest();
        float y_max = std::numeric_limits<float>::lowest();

        bool is_valid_box = false; // 标记是否有有效的角点

        for (size_t j = 0; j < 8; ++j) {
            double u = projected_points.at<double>(i * 8 + j, 0);
            double v = projected_points.at<double>(i * 8 + j, 1);

            // // 打印对应的原始三维点坐标
            // double original_x = pc(i, 0);
            // double original_y = pc(i, 1);
            // double original_z = pc(i, 2);

            // LOG(INFO) << "camera_" << index_cam << ", index_" << i 
            //         << " projected u: " << u << ", v: " << v 
            //         << " original 3D point: (" << original_x << ", " 
            //         << original_y << ", " << original_z << ")";

            // 检查当前角点是否在图像范围内
            if (u >= 0 && u <= img_Width && v >= 0 && v <= img_High) {
                is_valid_box = true; // 至少有一个角点在图像范围内
            }

            // 更新目标框的最小和最大值
            x_min = std::min(x_min, static_cast<float>(u));
            y_min = std::min(y_min, static_cast<float>(v));
            x_max = std::max(x_max, static_cast<float>(u));
            y_max = std::max(y_max, static_cast<float>(v));
        }

        // 如果没有有效的角点，跳过此目标框
        if (!is_valid_box) {
            // LOG(INFO) << "Box outside image bounds: " 
            //         << x_min << " " << y_min << " " 
            //         << x_max << " " << y_max;
            continue;
        }

        // 调整目标框的顶点值，使其在图像范围内
        x_min = std::max(0.0f, x_min);
        y_min = std::max(0.0f, y_min);
        x_max = std::min(static_cast<float>(img_Width), x_max);
        y_max = std::min(static_cast<float>(img_High), y_max);

        // 将调整后的目标框顶点值赋值给点云数据
        pc(i, 11) = x_min;
        pc(i, 12) = y_min;
        pc(i, 13) = x_max;
        pc(i, 14) = y_max;

        // LOG(INFO) << "Projected box for camera " << std::to_string(index_cam) 
        //           << ": (" << x_min << ", " << y_min 
        //           << ") - (" << x_max << ", " << y_max << ")";
    }

    // 匹配点云和相机目标，并进行目标信息融合
    MatchAndFuseTargets(pc, vecVideoResult, index_cam);
    // LOG(INFO) << "CFusionPreprocess::PcToVideoTransform ---- status : end!";
    return pc;
}


void CFusionPreprocess::MatchAndFuseTargets(xt::xarray<float>& pc, std::vector<xt::xarray<float>> vecVideoResult, size_t index_cam)
{   
    // LOG(INFO) << "CFusionPreprocess::MatchAndFuseTargets ---- status : start!";

    std::vector<xt::xarray<float>> m_vecNoMatchVideoResult;
    // 构建匈牙利算法的代价矩阵
    size_t num_lidar = pc.shape()[0];
    size_t num_camera = vecVideoResult[index_cam].shape()[0];

    // 如果点云目标或视频数据为空，直接返回
    if (num_lidar == 0 || vecVideoResult.size() == 0) {return ;}
    // xt::xarray<float> cost_matrix({num_lidar, num_camera});

    // 提取点云目标和图像目标的边界框
    xt::xarray<float> lidar_boxes = xt::view(pc, xt::all(), xt::range(11, 15));
    xt::xarray<float> camera_boxes = xt::view(vecVideoResult[index_cam], xt::all(), xt::range(11, 15));

    // 调用 iou_jit_new 计算 IoU
    // auto [overlaps, overlaps_new] = FunctionHub::iou_jit_new(lidar_boxes, camera_boxes, 1e-5);
    auto [overlaps, overlaps_new] = FunctionHub::iou_jit_new(lidar_boxes, camera_boxes, projectmatch_iou_thresh);


    // 使用 IoU 计算成本矩阵
    xt::xarray<float> cost_matrix = 1.0f - overlaps;

    // 执行匈牙利算法
    xt::xarray<int> assignment = run_hungarian_match(cost_matrix);

    // 将匹配上的图像目标检测框信息赋值给点云目标，并将点云目标的data_source改为 4
    std::vector<bool> matched_camera_indices(num_camera, false);
    for (size_t j = 0; j < assignment.shape(0); ++j)
    {
        int lidar_idx = assignment(j, 0);
        int camera_idx = assignment(j, 1);

        if (camera_idx != -1)
        {
            // 复制图像目标检测框信息
            pc(lidar_idx, 11) = vecVideoResult[index_cam](j, 11);
            pc(lidar_idx, 12) = vecVideoResult[index_cam](j, 12);
            pc(lidar_idx, 13) = vecVideoResult[index_cam](j, 13);
            pc(lidar_idx, 14) = vecVideoResult[index_cam](j, 14);

            if(pc(lidar_idx, 7) != vecVideoResult[index_cam](j, 7))
            {   
                // LOG(INFO) << "update class label : " << pc(lidar_idx, 7) << " to " << vecVideoResult[index_cam](j, 7);
                // pc(lidar_idx, 7) = vecVideoResult[index_cam](j, 7);     // 如果不等，用相机类别替换点云目标类别
            }
            
            // LOG(INFO) << "lefttop rightbottom: " << pc(lidar_idx, 11) << " " << pc(lidar_idx, 12) << " " << pc(lidar_idx, 13) << " " << pc(lidar_idx, 14) << "videolabel :" << vecVideoResult[index_cam](j, 7);

            pc(lidar_idx, 15) = 4;                                      // 目标来源为融合后的结果
            pc(lidar_idx, 16) = camera_idx;                             // 更新点云目标与相机序号的对应关系
            matched_camera_indices[camera_idx] = true;
            // LOG(INFO)  << "match success!!";
        }
    }

    // 保存未匹配上的图像目标
    std::vector<size_t> unmatched_indices;
    for(size_t k = 0; k < num_camera; ++k)
    {
        if (!matched_camera_indices[k])
        {
            unmatched_indices.push_back(k);
        }
    }

    if (!unmatched_indices.empty())
    {
        xt::xarray<float> no_match_result = xt::view(vecVideoResult[index_cam], xt::keep(unmatched_indices));
        m_vecNoMatchVideoResult.push_back(no_match_result);
    }
    // LOG(INFO) << "CFusionPreprocess::MatchAndFuseTargets ---- status : end!";
}