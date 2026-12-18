#
# Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
# Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
#

#
# Creates a new server on a new EC2 instance, whose ~/.spconfig declares SERVER_TYPE "default", so it can be updated
# with run_server_default_pre_update.py and run_server_default_update.py. Everything that should outlive an update
# belongs on the data volume, which is mounted at /data. Every setting except the args is hard-coded below.
#
# We run the following steps:
#
#     1.  Check the AMI and the key pair (whose name must match the file name of --ssh-key without its extension).
#         Create or find the security groups (see security_group_names).
#     2.  Launch the new instance, named <aws-instance-name>-new, with a small instance type, and once it has booted,
#         stop it, change its type to instance_type, and start it again (see spear.server.launch_aws_instance(...)).
#         Create and attach the data volume.
#     3.  Name the volumes that the instance was launched with from the AMI after their mount points. Format the data
#         volume, and then set up /etc/fstab, the firewall rules, and ~/.spconfig the same way that
#         run_server_default_update.py restores them on a new instance. Make the SSH user the owner of /data.
#     4.  Rename the new instance to <aws-instance-name>, which marks it as created.
#
# Like run_server_default_update.py, it is safe to fix the problem and run this script again with the same arguments if
# it fails or is interrupted, and it continues where it left off. To start over completely, run
# run_server_default_destroy.py, which destroys the instance and everything else that this script created.
#
# Requires the system ssh client. See run_server_default_pre_update.py for how AWS credentials are read.
#
# Example:
#
#     python run_server_default_create.py \
#         --aws-ami-id ami-00123456789abcdef \
#         --aws-instance-name my-aws-instance \
#         --aws-region my-region-1 \
#         --ssh-key ~/.ssh/aws/my-aws-key-pair.pem
#

import argparse
import shlex
import spear


parser = argparse.ArgumentParser()
parser.add_argument("--aws-ami-id", required=True) # AMI for the new instance
parser.add_argument("--aws-instance-name", required=True) # value of the new instance's Name tag
parser.add_argument("--aws-region", required=True)
parser.add_argument("--ssh-key", required=True)
parser.add_argument("--aws-profile")
parser.add_argument("--ssh-port", type=int, default=22)
parser.add_argument("--ssh-user", default="ubuntu")
args = parser.parse_args()

server_type = "default"

#
# Instance
#

# We use a GPU instance, so the server can render with Unreal Engine. The instance type, the volume sizes, and the IOPS
# and throughput can be changed later in the EC2 console.
instance_type = "g5.xlarge"
instance_metadata_options = {
    "HttpTokens": "required",
    "HttpPutResponseHopLimit": 2,
    "HttpEndpoint": "enabled",
    "HttpProtocolIpv6": "disabled",
    "InstanceMetadataTags": "disabled"}
root_volume_config = {"VolumeType": "gp3", "VolumeSize": 256, "Iops": 3000, "Throughput": 125}

# Maps the device name of each other volume that the AMI provides to its config (see spear.server.check_aws_ami(...)).
# Some AMIs (e.g., hardened Ubuntu AMIs) provide a small separate volume for /tmp as /dev/xvdk, so we enlarge it. If the
# AMI doesn't provide /dev/xvdk, remove its entry.
os_volume_configs = {"/dev/xvdk": {"VolumeType": "gp3", "VolumeSize": 256, "Iops": 3000, "Throughput": 125}}

# If security_group_names is empty, we create a security group named <aws-instance-name>-security-group in the default
# VPC, which opens the SSH port to this machine's public IP address. Otherwise, we use the security groups with these
# names in the default VPC (see spear.server.update_aws_security_groups(...)).
security_group_names = []

#
# Data volumes
#

# Sizes are in GiB. Each data volume is named <aws-instance-name>-volume-<name> (see
# spear.server.update_aws_data_volumes(...)).
data_volumes = [{"name": "data", "mount_point": "/data", "device_name": "/dev/sdf", "size": 1024}]
data_volume_config = {"VolumeType": "gp3", "Iops": 3000, "Throughput": 125}

#
# Remote config files
#

spconfig_str = """\
# See spear.server.get_remote_spconfig(...) for the format.
SP_CONFIG:
  SERVER_TYPE: "default" # IMPORTANT: must be set to "default" or "perforce" (affects server update logic)
  SYMLINKS: []
"""

fstab_options = "defaults,nofail"


#
# Remote (via SSH to the instance). Every remote command assumes that the instance runs Linux.
#

# A new filesystem's root dir is owned by root, so we make the SSH user its owner, so the SSH user can write to it
# without sudo.
def update_remote_data_mount_point_owners():
    spear.log("Updating owners of data mount points...")

    for data_volume in data_volumes:
        mount_point = data_volume["mount_point"]
        remote_stat = spear.server.get_remote_stat(args=args, path=mount_point)
        if remote_stat["owner"] == args.ssh_user and remote_stat["group"] == args.ssh_user:
            spear.log(f"{mount_point} is already owned by {args.ssh_user}.")
        else:
            spear.server.run_remote_cmd(args=args, remote_cmd=f"sudo -n chown {shlex.quote(args.ssh_user)}:{shlex.quote(args.ssh_user)} {shlex.quote(mount_point)}")

    spear.log("Finished updating owners of data mount points.")


#
# Common
#

def log_new_server(aws_instance, data_volume_ids):
    spear.log("New server:")
    spear.server.log_dict(d={
        "InstanceId": aws_instance["InstanceId"],
        "Name": args.aws_instance_name,
        "InstanceType": aws_instance["InstanceType"],
        "PublicIpAddress": aws_instance["PublicIpAddress"],
        "DataVolumes": [ f"{volume_id} ({data_volume['mount_point']})" for volume_id, data_volume in zip(data_volume_ids, data_volumes) ]})


if __name__ == "__main__":

    # local

    spear.server.check_local_ssh(args=args)
    local_public_ip_address = spear.server.get_local_public_ip_address()

    # aws

    aws_session = spear.server.create_aws_session(aws_region=args.aws_region, aws_profile=args.aws_profile)
    spear.server.check_aws_caller_identity(aws_session=aws_session)
    aws_instance = spear.server.get_aws_instance_or_new_instance(args=args, aws_session=aws_session)

    if aws_instance is not None and spear.server.get_aws_tag(resource=aws_instance, key="Name") == args.aws_instance_name:

        spear.log(
            f"The instance {aws_instance['InstanceId']} is already named '{args.aws_instance_name}', so it has already been created, ",
            "and there is nothing to do.")

    else:

        image = spear.server.check_aws_ami(args=args, aws_session=aws_session, root_volume_config=root_volume_config, os_volume_configs=os_volume_configs, data_volumes=data_volumes)
        key_name = spear.server.check_aws_key_pair(args=args, aws_session=aws_session)
        vpc_id = spear.server.get_aws_default_vpc_id(args=args, aws_session=aws_session)
        security_group_ids = spear.server.update_aws_security_groups(args=args, aws_session=aws_session, vpc_id=vpc_id, local_public_ip_address=local_public_ip_address, security_group_names=security_group_names, ports=[args.ssh_port])

        if aws_instance is None:
            instance_id = spear.server.launch_aws_instance(args=args, aws_session=aws_session, image=image, key_name=key_name, security_group_ids=security_group_ids, instance_metadata_options=instance_metadata_options, root_volume_config=root_volume_config, os_volume_configs=os_volume_configs)
        else:
            instance_id = aws_instance["InstanceId"]

        aws_instance = spear.server.update_aws_instance_type(aws_session=aws_session, instance_id=instance_id, instance_type=instance_type)
        data_volume_ids = spear.server.update_aws_data_volumes(args=args, aws_session=aws_session, aws_instance=aws_instance, data_volumes=data_volumes, data_volume_config=data_volume_config)
        spear.server.check_aws_security_groups(args=args, aws_session=aws_session, aws_instance=aws_instance)

        # remote

        args.ssh_host = aws_instance["PublicIpAddress"]
        spear.server.wait_for_remote_ssh(args=args)
        spear.server.wait_for_remote_cloud_init(args=args)
        os_volume_mount_points = spear.server.get_remote_os_volume_mount_points(args=args, image=image, aws_instance=aws_instance)
        spear.server.update_aws_os_volume_names(args=args, aws_session=aws_session, aws_instance=aws_instance, os_volume_mount_points=os_volume_mount_points)
        spear.server.update_remote_data_volume_filesystems(args=args, data_volume_ids=data_volume_ids)
        saved = spear.server.get_remote_new_server_saved(args=args, data_volumes=data_volumes, data_volume_ids=data_volume_ids, spconfig_str=spconfig_str, fstab_options=fstab_options, firewall_ports=[])
        spear.server.update_remote_new_instance(args=args, saved=saved, new_instance=aws_instance, server_type=server_type)
        update_remote_data_mount_point_owners()

        # aws

        spear.server.rename_aws_new_instance(args=args, aws_session=aws_session, new_instance_id=instance_id)

        log_new_server(aws_instance=aws_instance, data_volume_ids=data_volume_ids)
        spear.log("To update this instance later, run run_server_default_pre_update.py and run_server_default_update.py.")

    spear.log("Done.")
